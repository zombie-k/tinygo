"""host/desktop/voice/feedback.py — 全软依赖本地短提示音与可选离线 TTS（零第三方依赖）。

设计原则：
  - 纯标准库 math/struct/wave 在内存合成 16kHz 单声道短 WAV，零磁盘临时文件、零音频库硬依赖。
  - 播音后端按 pw-play -> aplay -> noop 降级；离线 TTS 按 piper -> spd-say -l zh -> espeak-ng -> noop 降级。
  - 单守护工作线程队列异步播放，绝不阻塞主线程或急停；离屏/无音频设备/单元测试环境静默降级。
  - 克制播报策略：仅播报只读 query 查询答案与拒答/中止原因，普通动作完成仅响 done 提示音。
"""

from __future__ import annotations

import functools
import io
import math
import os
import queue
import shutil
import struct
import subprocess
import sys
import threading
import wave
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

TONE_SAMPLE_RATE = 16000
TONE_NAMES = ("rec_start", "rec_stop", "done", "reject", "estop")
ENV_PIPER_MODEL = "CAR_PIPER_MODEL"
DEFAULT_PIPER_DIR = Path.home() / ".cache" / "tinygo-car" / "piper"

# (freq_hz, duration_ms, amplitude)；freq_hz=0 表示静音间隔
_TONE_SPECS: Dict[str, Tuple[Tuple[float, int, float], ...]] = {
    "rec_start": ((660.0, 45, 0.25),),
    "rec_stop": ((520.0, 35, 0.22),),
    "done": ((660.0, 45, 0.22), (880.0, 45, 0.25)),
    "reject": ((300.0, 120, 0.28),),
    "estop": ((960.0, 40, 0.35), (0.0, 20, 0.0), (960.0, 40, 0.35)),
}


def _is_headless_or_test() -> bool:
    return (
        os.environ.get("QT_QPA_PLATFORM", "").strip().lower() == "offscreen"
        or os.environ.get("TINYGO_VOICE_SILENT", "").strip() == "1"
        or "unittest" in sys.modules
    )


@functools.lru_cache(maxsize=32)
def synthesize_tone_wav(name: str, sample_rate: int = TONE_SAMPLE_RATE) -> bytes:
    """用纯标准库在内存生成 16kHz 单声道 S16_LE 短 WAV 提示音（带 3ms 淡入淡出防爆音）。"""
    spec = _TONE_SPECS.get(name)
    if spec is None:
        raise ValueError(f"未知提示音名称: {name}")
    samples: List[int] = []
    fade_n = max(1, int(round(sample_rate * 0.003)))
    for freq_hz, dur_ms, amp in spec:
        count = max(1, int(round(sample_rate * (dur_ms / 1000.0))))
        if freq_hz <= 0.0 or amp <= 0.0:
            samples.extend([0] * count)
            continue
        omega = 2.0 * math.pi * freq_hz / float(sample_rate)
        eff_fade = min(fade_n, count // 2)
        for i in range(count):
            env = 1.0
            if eff_fade > 0:
                if i < eff_fade:
                    env = i / float(eff_fade)
                elif i >= count - eff_fade:
                    env = (count - 1 - i) / float(eff_fade)
            val = int(round(32767.0 * amp * env * math.sin(omega * i)))
            samples.append(max(-32768, min(32767, val)))

    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(struct.pack(f"<{len(samples)}h", *samples))
    return buf.getvalue()


def _resolve_piper_model(explicit: Optional[str] = None) -> Optional[str]:
    cand = (explicit or os.environ.get(ENV_PIPER_MODEL, "")).strip()
    if cand:
        p = Path(cand).expanduser()
        return str(p) if p.is_file() else None
    if DEFAULT_PIPER_DIR.is_dir():
        for p in sorted(DEFAULT_PIPER_DIR.glob("*.onnx")):
            if p.is_file():
                return str(p)
    return None


class AudioFeedback:
    """单守护工作线程异步音频反馈：本地短提示音（默认开）+ 克制离线 TTS（默认关）。"""

    def __init__(
        self,
        *,
        beep_enabled: bool = True,
        tts_enabled: bool = False,
        beep_backend: Optional[str] = None,
        tts_backend: Optional[str] = None,
        piper_model: Optional[str] = None,
        allow_headless: bool = False,
        runner: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._lock = threading.Lock()
        self._beep_enabled = bool(beep_enabled)
        self._tts_enabled = bool(tts_enabled)
        self._runner = runner or subprocess.run
        self._piper_model = _resolve_piper_model(piper_model)
        self._closed = False

        headless = (not allow_headless) and _is_headless_or_test()
        self._beep_backend, self._beep_bin = self._detect_beep(beep_backend, headless)
        self._tts_backend, self._tts_bin = self._detect_tts(tts_backend, headless)
        self._tones: Dict[str, bytes] = {}
        self._flush_cond = threading.Condition(self._lock)
        self._pending_jobs = 0

        self._q: "queue.Queue[Optional[Tuple[str, str]]]" = queue.Queue(maxsize=8)
        self._worker: Optional[threading.Thread] = None
        if self._beep_backend != "noop" or self._tts_backend != "noop":
            self._worker = threading.Thread(target=self._run_worker, daemon=True, name="voice-feedback")
            self._worker.start()

    @staticmethod
    def _detect_beep(preferred: Optional[str], headless: bool) -> Tuple[str, str]:
        if preferred is not None:
            if preferred == "noop":
                return "noop", ""
            return preferred, shutil.which(preferred) or preferred
        if headless:
            return "noop", ""
        for name in ("pw-play", "aplay"):
            found = shutil.which(name)
            if found:
                return name, found
        return "noop", ""

    def _detect_tts(self, preferred: Optional[str], headless: bool) -> Tuple[str, str]:
        if preferred is not None:
            if preferred == "noop":
                return "noop", ""
            return preferred, shutil.which(preferred) or preferred
        if headless:
            return "noop", ""
        piper_bin = shutil.which("piper")
        if piper_bin and self._piper_model and self._beep_backend != "noop":
            return "piper", piper_bin
        for name in ("spd-say", "espeak-ng"):
            found = shutil.which(name)
            if found:
                return name, found
        return "noop", ""

    @property
    def beep_enabled(self) -> bool:
        with self._lock:
            return self._beep_enabled

    @property
    def tts_enabled(self) -> bool:
        with self._lock:
            return self._tts_enabled

    @property
    def beep_backend(self) -> str:
        return self._beep_backend

    @property
    def tts_backend(self) -> str:
        return self._tts_backend

    def set_beep_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._beep_enabled = bool(enabled)

    def set_tts_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._tts_enabled = bool(enabled)

    def _enqueue(self, kind: str, payload: str, *, urgent: bool = False) -> None:
        if self._closed or self._worker is None:
            return
        dropped = 0
        if urgent:
            while True:
                try:
                    self._q.get_nowait()
                    self._q.task_done()
                    dropped += 1
                except queue.Empty:
                    break
        enqueued = False
        try:
            self._q.put_nowait((kind, payload))
            enqueued = True
        except queue.Full:
            try:
                self._q.get_nowait()
                self._q.task_done()
                dropped += 1
            except queue.Empty:
                pass
            try:
                self._q.put_nowait((kind, payload))
                enqueued = True
            except queue.Full:
                pass
        with self._flush_cond:
            self._pending_jobs = max(0, self._pending_jobs - dropped + (1 if enqueued else 0))
            if self._pending_jobs == 0:
                self._flush_cond.notify_all()

    def beep(self, name: str) -> None:
        """非阻塞入队本地提示音。"""
        if name not in _TONE_SPECS:
            return
        if not self.beep_enabled or self._beep_backend == "noop":
            return
        self._enqueue("beep", name, urgent=(name == "estop"))

    def speak(self, text: str) -> None:
        """非阻塞入队简短离线 TTS 播报（仅当 tts_enabled=True 且后端可用时生效）。"""
        clean = str(text or "").strip()
        if not clean or not self.tts_enabled or self._tts_backend == "noop":
            return
        self._enqueue("tts", clean[:120])

    def notify_result(self, res: Any) -> None:
        """按克制策略触发结果反馈：普通动作仅响 done；仅播报 query 答案与拒答/中止原因。"""
        steps = getattr(res, "steps", None) or []
        status = str(getattr(res, "status", "") or "")
        reply = str(getattr(res, "reply", "") or "").strip()
        ok = bool(getattr(res, "ok", False))

        has_stop = any(isinstance(s, dict) and s.get("op") == "stop" for s in steps)
        if has_stop:
            self.beep("estop")
            return

        if ok:
            self.beep("done")
            is_query = bool(steps) and all(isinstance(s, dict) and s.get("op") == "query" for s in steps)
            if is_query and reply:
                self.speak(reply)
            return

        if status in ("rejected", "aborted", "error"):
            self.beep("reject")
            if reply:
                self.speak(reply)

    def _play_wav_bytes(self, wav_bytes: bytes) -> None:
        if self._beep_backend == "pw-play":
            cmd = [self._beep_bin, "-"]
        elif self._beep_backend == "aplay":
            cmd = [self._beep_bin, "-q", "-"]
        else:
            return
        self._runner(
            cmd,
            input=wav_bytes,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
            check=False,
        )

    def _speak_sync(self, text: str) -> None:
        if self._tts_backend == "piper" and self._piper_model:
            proc = self._runner(
                [self._tts_bin, "--model", self._piper_model, "--output_file", "-"],
                input=text.encode("utf-8"),
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                timeout=5.0,
                check=False,
            )
            wav_out = getattr(proc, "stdout", b"") or b""
            if wav_out:
                self._play_wav_bytes(wav_out)
            return
        if self._tts_backend == "spd-say":
            cmd = [self._tts_bin, "-l", "zh", text]
        elif self._tts_backend == "espeak-ng":
            cmd = [self._tts_bin, "-v", "zh", text]
        else:
            return
        self._runner(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5.0,
            check=False,
        )

    def _run_worker(self) -> None:
        while True:
            item = self._q.get()
            try:
                if item is None:
                    return
                kind, payload = item
                if kind == "beep":
                    wav = self._tones.get(payload)
                    if wav is None:
                        wav = synthesize_tone_wav(payload)
                        self._tones[payload] = wav
                    self._play_wav_bytes(wav)
                elif kind == "tts":
                    self._speak_sync(payload)
            except Exception:  # noqa: BLE001 - 音频故障永不拖垮主控链
                pass
            finally:
                self._q.task_done()
                if item is not None:
                    with self._flush_cond:
                        self._pending_jobs = max(0, self._pending_jobs - 1)
                        if self._pending_jobs == 0:
                            self._flush_cond.notify_all()

    def flush(self, timeout: float = 2.0) -> None:
        """等待队列中已有播放任务排空（基于 Condition，零抛弃型线程）。"""
        if self._worker is None:
            return
        with self._flush_cond:
            self._flush_cond.wait_for(lambda: self._pending_jobs == 0, timeout=timeout)

    def close(self) -> None:
        self._closed = True
        if self._worker is not None and self._worker.is_alive():
            try:
                self._q.put_nowait(None)
            except queue.Full:
                pass
            self._worker.join(timeout=0.5)
