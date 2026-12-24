"""host/desktop/voice/planner.py — CommandPlanner 协议与可中断零依赖 OllamaPlanner（http.client）。"""

from __future__ import annotations

import http.client
import json
import math
import re
import socket
import threading
import time
import urllib.parse
from typing import Any, Dict, List, Optional, Protocol, Set, Tuple

from .schema import LLM_ALLOWED_OPS, OLLAMA_JSON_SCHEMA, SYSTEM_PROMPT, VoicePlan

_CODE_FENCE_RE = re.compile(r"^\s*```(?:json)?\s*(.*?)\s*```\s*$", re.DOTALL | re.IGNORECASE)
_ALLOWED_TOP_KEYS = frozenset(OLLAMA_JSON_SCHEMA["properties"].keys())
_JSON_TYPE_MAP: Dict[str, Tuple[type, ...]] = {
    "string": (str,),
    "integer": (int, float),
    "number": (int, float),
    "boolean": (bool,),
}
_STEP_KEY_TYPES: Dict[str, Tuple[type, ...]] = {
    k: _JSON_TYPE_MAP[spec["type"]]
    for k, spec in OLLAMA_JSON_SCHEMA["properties"]["steps"]["items"]["properties"].items()
    if k != "topic"
}


class CommandPlanner(Protocol):
    """自然语言 -> 结构化动作计划接口（预留可选 jpeg 参数供未来云端 VLM 接入）。"""

    def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
        ...


def _strip_code_fence(text: str) -> str:
    s = str(text or "").strip()
    m = _CODE_FENCE_RE.match(s)
    return m.group(1).strip() if m else s


def _reject_non_finite(val: str) -> None:
    raise ValueError(f"模型输出包含非法数值常量: {val}")


def _validate_llm_payload(parsed: Any) -> Tuple[Optional[bool], List[Dict[str, Any]], str, Optional[str]]:
    """对 format='json' 下的 LLM 输出做严格键名与类型校验，返回 (ok, steps, reason, error_or_None)。"""
    if not isinstance(parsed, dict):
        return None, [], "", "模型输出非 JSON 对象"
    extra_top = set(parsed.keys()) - _ALLOWED_TOP_KEYS
    if extra_top:
        return None, [], "", f"模型输出包含非法顶层字段: {sorted(extra_top)}"
    raw_ok = parsed.get("ok")
    if not isinstance(raw_ok, bool):
        return None, [], "", "模型输出缺少合法布尔字段 ok"
    raw_steps = parsed.get("steps")
    if not isinstance(raw_steps, list):
        return None, [], "", "模型输出缺少列表字段 steps"
    raw_reason = parsed.get("reason", "")
    if raw_reason is not None and not isinstance(raw_reason, str):
        return None, [], "", "模型输出 reason 字段类型非法"
    reason = str(raw_reason or "").strip()

    steps: List[Dict[str, Any]] = []
    for item in raw_steps:
        if not isinstance(item, dict):
            return None, [], "", "模型输出步骤非 JSON 对象"
        op = item.get("op")
        if not isinstance(op, str) or op.strip().lower() not in LLM_ALLOWED_OPS:
            return None, [], "", f"模型输出非法操作类型: {op!r}"
        clean_step: Dict[str, Any] = {}
        for k, v in item.items():
            if k not in _STEP_KEY_TYPES:
                return None, [], "", f"模型输出步骤包含非法字段: {k}"
            if v is None:
                continue
            expected = _STEP_KEY_TYPES[k]
            if expected == (bool,):
                if not isinstance(v, bool):
                    return None, [], "", f"步骤字段 {k} 需为布尔值"
            else:
                if isinstance(v, bool) or not isinstance(v, expected):
                    return None, [], "", f"步骤字段 {k} 类型非法"
                if isinstance(v, float) and not math.isfinite(v):
                    return None, [], "", f"步骤字段 {k} 包含非有限数值"
            clean_step[k] = v.strip().lower() if k == "op" else v
        steps.append(clean_step)

    return raw_ok, steps, reason, None


class OllamaPlanner:
    """对接本机 Ollama /api/chat 的确定性 JSON 解析器（标准库 http.client，支持主动断连中止 GPU 推理）。"""

    def __init__(
        self,
        *,
        model: str = "qwen2.5:3b",
        base_url: str = "http://127.0.0.1:11434",
        timeout_s: float = 15.0,
        cold_timeout_s: Optional[float] = None,
        keep_alive: str = "30m",
        num_ctx: int = 1024,
        num_predict: int = 128,
    ) -> None:
        self.model = str(model or "qwen2.5:3b").strip()
        self.base_url = str(base_url or "http://127.0.0.1:11434").rstrip("/")
        self.timeout_s = max(1.0, float(timeout_s))
        self.cold_timeout_s = (
            max(self.timeout_s, float(cold_timeout_s))
            if cold_timeout_s is not None
            else max(self.timeout_s, 45.0)
        )
        self.keep_alive = str(keep_alive)
        self.num_ctx = int(num_ctx)
        self.num_predict = int(num_predict)

        parsed_url = urllib.parse.urlparse(self.base_url)
        self._scheme = (parsed_url.scheme or "http").lower()
        self._host = parsed_url.hostname or "127.0.0.1"
        self._port = parsed_url.port or (443 if self._scheme == "https" else 80)
        base_path = (parsed_url.path or "").rstrip("/")
        self._chat_path = f"{base_path}/api/chat"

        self._conn_lock = threading.Lock()
        self._inflight: Set[http.client.HTTPConnection] = set()
        self._abort_seq = 0
        self._warmed_up = False

    def abort_inflight(self) -> int:
        """主动关闭在途 HTTP 套接字，通知 Ollama 服务端立即中止 GPU 推理。"""
        with self._conn_lock:
            self._abort_seq += 1
            conns = list(self._inflight)
            self._inflight.clear()
        closed = 0
        for conn in conns:
            try:
                sock = getattr(conn, "sock", None)
                if sock is not None:
                    try:
                        sock.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
                conn.close()
                closed += 1
            except Exception:  # noqa: BLE001
                pass
        return closed

    def _make_connection(self, timeout_s: float) -> http.client.HTTPConnection:
        if self._scheme == "https":
            return http.client.HTTPSConnection(self._host, self._port, timeout=timeout_s)
        return http.client.HTTPConnection(self._host, self._port, timeout=timeout_s)

    def _post_chat(
        self,
        user_text: str,
        *,
        num_predict: Optional[int] = None,
        timeout_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        eff_timeout = (
            float(timeout_s)
            if timeout_s is not None
            else (self.timeout_s if self._warmed_up else self.cold_timeout_s)
        )
        body = {
            "model": self.model,
            "stream": False,
            "keep_alive": self.keep_alive,
            "format": "json",
            "options": {
                "temperature": 0,
                "num_ctx": self.num_ctx,
                "num_predict": self.num_predict if num_predict is None else int(num_predict),
            },
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_text},
            ],
        }
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")

        with self._conn_lock:
            start_abort_seq = self._abort_seq
        conn = self._make_connection(eff_timeout)
        with self._conn_lock:
            if self._abort_seq != start_abort_seq:
                raise RuntimeError("Ollama 请求已主动中止")
            self._inflight.add(conn)

        try:
            with self._conn_lock:
                if self._abort_seq != start_abort_seq or conn not in self._inflight:
                    raise RuntimeError("Ollama 请求已主动中止")
            conn.request(
                "POST",
                self._chat_path,
                body=data,
                headers={"Content-Type": "application/json"},
            )
            resp = conn.getresponse()
            raw_bytes = resp.read()
            status = resp.status
            reason_phrase = resp.reason
        except (TimeoutError, socket.timeout) as exc:
            with self._conn_lock:
                aborted = self._abort_seq != start_abort_seq
            if aborted:
                raise RuntimeError("Ollama 请求已主动中止") from exc
            raise RuntimeError(f"Ollama 请求超时 (>{eff_timeout:.1f}s)") from exc
        except (OSError, http.client.HTTPException) as exc:
            with self._conn_lock:
                aborted = self._abort_seq != start_abort_seq
            if aborted:
                raise RuntimeError("Ollama 请求已主动中止") from exc
            raise RuntimeError(f"无法连接 Ollama ({self.base_url}): {exc}") from exc
        finally:
            with self._conn_lock:
                self._inflight.discard(conn)
            try:
                conn.close()
            except Exception:  # noqa: BLE001
                pass

        raw = raw_bytes.decode("utf-8", errors="replace")
        if status >= 400:
            raise RuntimeError(f"Ollama HTTP {status}: {raw[:160] or reason_phrase}")

        try:
            parsed_resp = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"Ollama 返回非 JSON: {raw[:120]}") from exc
        self._warmed_up = True
        return parsed_resp

    def warmup(self) -> float:
        """后台静默预热固定 System Prompt KV 缓存，返回耗时（ms）。"""
        t0 = time.monotonic()
        self._post_chat("停", num_predict=16, timeout_s=self.cold_timeout_s)
        return round((time.monotonic() - t0) * 1000.0, 1)

    def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
        """将单条中文/中英指令解析为 VoicePlan（忽略动态 state/jpeg 以死守 KV 前缀缓存）。"""
        _ = state, jpeg
        t0 = time.monotonic()
        resp = self._post_chat(str(text or "").strip())
        latency_ms = round((time.monotonic() - t0) * 1000.0, 1)

        msg = resp.get("message") or {}
        content = _strip_code_fence(str(msg.get("content") or ""))
        if not content:
            return VoicePlan(
                ok=False,
                steps=[],
                reason="模型未返回内容",
                source="llm",
                latency_ms=latency_ms,
                raw_json="",
            )
        try:
            parsed = json.loads(content, parse_constant=_reject_non_finite)
        except (json.JSONDecodeError, ValueError):
            return VoicePlan(
                ok=False,
                steps=[],
                reason="模型输出格式非法",
                source="llm",
                latency_ms=latency_ms,
                raw_json=content,
            )

        ok, steps, reason, val_err = _validate_llm_payload(parsed)
        if val_err is not None or ok is None:
            return VoicePlan(
                ok=False,
                steps=[],
                reason=val_err or "模型输出结构非法",
                source="llm",
                latency_ms=latency_ms,
                raw_json=content,
            )

        return VoicePlan(
            ok=ok,
            steps=steps,
            reason=reason,
            source="llm",
            latency_ms=latency_ms,
            raw_json=content,
        )
