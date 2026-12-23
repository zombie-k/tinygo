"""host/desktop/voice/planner.py — CommandPlanner 协议与零依赖 OllamaPlanner（urllib.request）。"""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request
from typing import Any, Dict, Optional, Protocol

from .schema import OLLAMA_JSON_SCHEMA, SYSTEM_PROMPT, VoicePlan


class CommandPlanner(Protocol):
    """自然语言 -> 结构化动作计划接口（预留可选 jpeg 参数供未来云端 VLM 接入）。"""

    def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
        ...


class OllamaPlanner:
    """对接本机 Ollama /api/chat 的确定性结构化 JSON 解析器（仅用 Python 标准库）。"""

    def __init__(
        self,
        *,
        model: str = "qwen2.5:3b",
        base_url: str = "http://127.0.0.1:11434",
        timeout_s: float = 15.0,
        keep_alive: str = "30m",
        num_ctx: int = 2048,
        num_predict: int = 160,
    ) -> None:
        self.model = str(model or "qwen2.5:3b").strip()
        self.base_url = str(base_url or "http://127.0.0.1:11434").rstrip("/")
        self.timeout_s = max(1.0, float(timeout_s))
        self.keep_alive = str(keep_alive)
        self.num_ctx = int(num_ctx)
        self.num_predict = int(num_predict)

    def _post_chat(self, user_text: str, *, num_predict: Optional[int] = None) -> Dict[str, Any]:
        body = {
            "model": self.model,
            "stream": False,
            "keep_alive": self.keep_alive,
            "format": OLLAMA_JSON_SCHEMA,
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
        req = urllib.request.Request(
            f"{self.base_url}/api/chat",
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
        except urllib.error.HTTPError as exc:
            detail = ""
            try:
                detail = exc.read().decode("utf-8", errors="replace")[:160]
            except Exception:
                pass
            raise RuntimeError(f"Ollama HTTP {exc.code}: {detail or exc.reason}") from exc
        except urllib.error.URLError as exc:
            raise RuntimeError(f"无法连接 Ollama ({self.base_url}): {exc.reason}") from exc
        except TimeoutError as exc:
            raise RuntimeError(f"Ollama 请求超时 (>{self.timeout_s:.1f}s)") from exc

        try:
            return json.loads(raw)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"Ollama 返回非 JSON: {raw[:120]}") from exc

    def warmup(self) -> float:
        """后台静默预热固定 System Prompt KV 缓存，返回耗时（ms）。"""
        t0 = time.monotonic()
        self._post_chat("停", num_predict=16)
        return round((time.monotonic() - t0) * 1000.0, 1)

    def plan(self, text: str, *, state: Optional[Dict[str, Any]] = None, jpeg: bytes = b"") -> VoicePlan:
        """将单条中文/中英指令解析为 VoicePlan（忽略动态 state/jpeg 以死守 KV 前缀缓存）。"""
        _ = state, jpeg
        t0 = time.monotonic()
        resp = self._post_chat(str(text or "").strip())
        latency_ms = round((time.monotonic() - t0) * 1000.0, 1)

        msg = resp.get("message") or {}
        content = str(msg.get("content") or "").strip()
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
            parsed = json.loads(content)
        except json.JSONDecodeError:
            return VoicePlan(
                ok=False,
                steps=[],
                reason="模型输出格式非法",
                source="llm",
                latency_ms=latency_ms,
                raw_json=content,
            )
        if not isinstance(parsed, dict):
            return VoicePlan(
                ok=False,
                steps=[],
                reason="模型输出非 JSON 对象",
                source="llm",
                latency_ms=latency_ms,
                raw_json=content,
            )

        ok = bool(parsed.get("ok"))
        raw_steps = parsed.get("steps")
        steps = [s for s in raw_steps if isinstance(s, dict)] if isinstance(raw_steps, list) else []
        reason = str(parsed.get("reason") or "").strip()
        return VoicePlan(
            ok=ok,
            steps=steps,
            reason=reason,
            source="llm",
            latency_ms=latency_ms,
            raw_json=content,
        )
