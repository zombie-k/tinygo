"""host/desktop/voice/feedback.py — 纯 stdlib WAV 提示音（默认开）+ 克制离线 TTS（默认关）。

线程与软依赖约定：
  - 后台单队列播放线程串行输出音频，避免多路并发抢占声卡；
  - 提示音仅用标准库 wave + aplay/paplay/winsound，TTS 按需探测 espeak-ng/piper/say 软依赖。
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
    """用纯标准库在内存生成 16kHz 单声道 S16_LE 短 WAV 提示音。"""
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
        ef = min(fade_n, count // 2)
        for i in range(count):
            env = (i / float(ef)) if (ef > 0 and i < ef) else (((count - 1 - i) / float(ef)) if (ef > 0 and i >= count - ef) else 1.0)
            samples.append(max(-32768, min(32767, int(round(32767.0 * amp * env * math.sin(omega * i))))))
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
    """单工作线程异步音频反馈：本地提示音（默认开）+ 克制离线 TTS（默认关）。"""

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
        self._flush_cond = threading.Condition(self._lock)
        self._beep_enabled = bool(beep_enabled)
        self._tts_enabled = bool(tts_enabled)
        self._runner = runner or subprocess.run
        self._piper_model = _resolve_piper_model(piper_model)
        self._closed = False
        self._pending = 0
        self._tones: Dict[str, bytes] = {}

        headless = (not allow_headless) and _is_headless_or_test()
        self._beep_backend, self._beep_bin = self._detect_beep(beep_backend, headless)
        self._tts_backend, self._tts_bin = self._detect_tts(tts_backend, headless)
        self._q: "queue.Queue[Optional[Tuple[str, str]]]" = queue.Queue(maxsize=8)
        self._worker: Optional[threading.Thread] = None
        if self._beep_backend != "noop" or self._tts_backend != "noop":
            self._worker = threading.Thread(target=self._run_worker, daemon=True, name="voice-feedback")
            self._worker.start()

    @staticmethod
    def _detect_beep(preferred: Optional[str], headless: bool) -> Tuple[str, str]:
        if preferred is not None:
            return ("noop", "") if preferred == "noop" else (preferred, shutil.which(preferred) or preferred)
        if headless:
            return "noop", ""
        for name in ("pw-play", "aplay"):
            found = shutil.which(name)
            if found:
                return name, found
        return "noop", ""

    def _detect_tts(self, preferred: Optional[str], headless: bool) -> Tuple[str, str]:
        if preferred is not None:
            return ("noop", "") if preferred == "noop" else (preferred, shutil.which(preferred) or preferred)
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
        enq = False
        try:
            self._q.put_nowait((kind, payload))
            enq = True
        except queue.Full:
            try:
                self._q.get_nowait()
                self._q.task_done()
                dropped += 1
                self._q.put_nowait((kind, payload))
                enq = True
            except queue.Empty:
                pass
        with self._flush_cond:
            self._pending = max(0, self._pending - dropped + (1 if enq else 0))
            if self._pending == 0:
                self._flush_cond.notify_all()

    def beep(self, name: str) -> None:
        if name in _TONE_SPECS and self.beep_enabled and self._beep_backend != "noop":
            self._enqueue("beep", name, urgent=(name == "estop"))

    def speak(self, text: str) -> None:
        clean = str(text or "").strip()
        if clean and self.tts_enabled and self._tts_backend != "noop":
            self._enqueue("tts", clean[:120])

    def notify_result(self, res: Any) -> None:
        """克制播报策略：普通动作仅响 done 提示音；仅播报只读 query 答案与拒答/中止原因。"""
        steps = getattr(res, "steps", None) or []
        status = str(getattr(res, "status", "") or "")
        reply = str(getattr(res, "reply", "") or "").strip()
        ok = bool(getattr(res, "ok", False))
        if any(isinstance(s, dict) and s.get("op") == "stop" for s in steps):
            self.beep("estop")
            return
        if ok:
            self.beep("done")
            if steps and all(isinstance(s, dict) and s.get("op") == "query" for s in steps) and reply:
                self.speak(reply)
            return
        if status in ("rejected", "aborted", "error"):
            self.beep("reject")
            if reply:
                self.speak(reply)

    def _play_wav(self, wav_bytes: bytes) -> None:
        if self._beep_backend == "pw-play":
            cmd = [self._beep_bin, "-"]
        elif self._beep_backend == "aplay":
            cmd = [self._beep_bin, "-q", "-"]
        else:
            return
        self._runner(cmd, input=wav_bytes, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.0, check=False)

    def _speak_sync(self, text: str) -> None:
        if self._tts_backend == "piper" and self._piper_model:
            proc = self._runner(
                [self._tts_bin, "--model", self._piper_model, "--output_file", "-"],
                input=text.encode("utf-8"), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=5.0, check=False,
            )
            if getattr(proc, "stdout", b""):
                self._play_wav(proc.stdout)
            return
        if self._tts_backend == "spd-say":
            cmd = [self._tts_bin, "-l", "zh", text]
        elif self._tts_backend == "espeak-ng":
            cmd = [self._tts_bin, "-v", "zh", text]
        else:
            return
        self._runner(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5.0, check=False)

    def _run_worker(self) -> None:
        while True:
            item = self._q.get()
            try:
                if item is None:
                    return
                kind, payload = item
                if kind == "beep":
                    wav = self._tones.setdefault(payload, synthesize_tone_wav(payload))
                    self._play_wav(wav)
                elif kind == "tts":
                    self._speak_sync(payload)
            except Exception:
                pass
            finally:
                self._q.task_done()
                if item is not None:
                    with self._flush_cond:
                        self._pending = max(0, self._pending - 1)
                        if self._pending == 0:
                            self._flush_cond.notify_all()

    def flush(self, timeout: float = 2.0) -> None:
        if self._worker is not None:
            with self._flush_cond:
                self._flush_cond.wait_for(lambda: self._pending == 0, timeout=timeout)

    def close(self) -> None:
        self._closed = True
        if self._worker is not None and self._worker.is_alive():
            try:
                self._q.put_nowait(None)
            except queue.Full:
                pass
            self._worker.join(timeout=0.5)
