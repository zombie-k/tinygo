"""host/desktop/voice/asr.py — 纯 stdlib AudioGate + PTT 录音（sounddevice/arecord）+ 惰性 CPU SenseVoice ASR。

线程与软依赖约定：
  - 录音与离线推理均在工作线程执行；sounddevice / sherpa-onnx / numpy 均为按需惰性软依赖，缺席时自动回退或优雅降级。
"""
from __future__ import annotations

import array
import atexit
from collections import deque
import importlib
import importlib.util
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Optional, Tuple, Union

SAMPLE_RATE = 16000
CHANNELS = 1
DEFAULT_MAX_DURATION_S = 10.0
DEFAULT_ASR_MODEL_DIR = Path.home() / ".cache" / "tinygo-car" / "sense-voice"
ENV_ASR_MODEL_DIR = "CAR_ASR_MODEL_DIR"
MODEL_FILENAME = "model.int8.onnx"
TOKENS_FILENAME = "tokens.txt"

_TAG_RE = re.compile(r"<\|[^|>]+\|>")
_ACTIVE_PROCS_LOCK = threading.Lock()
_ACTIVE_PROCS: set[subprocess.Popen] = set()
_NP_CACHE: Any = False


def _try_numpy() -> Any:
    global _NP_CACHE
    if _NP_CACHE is False:
        try:
            _NP_CACHE = importlib.import_module("numpy")
        except ImportError:
            _NP_CACHE = None
    return _NP_CACHE


class ASRError(RuntimeError):
    """录音或本地 ASR 失败。"""


class AudioGateError(ASRError):
    """音频前端质量门控拒答（过短、纯静音或按键咔哒声，0ms 拦截）。"""


@dataclass(frozen=True)
class AudioGate:
    """纯 stdlib 音频前端门控（有 numpy 时自动走向量化路径）。"""

    min_duration_s: float = 0.20
    min_peak: Optional[float] = None
    min_rms: float = 0.004
    click_max_duration_s: float = 0.35
    click_edge_ms: float = 30.0

    def __post_init__(self) -> None:
        eff_peak = (0.0 if self.min_rms <= 0 else 0.015) if self.min_peak is None else float(self.min_peak)
        object.__setattr__(self, "min_peak", eff_peak)

    @staticmethod
    def _peak_rms(samples: Any) -> Tuple[float, float]:
        n = len(samples)
        if n == 0:
            return 0.0, 0.0
        np = _try_numpy()
        if np is not None and isinstance(samples, np.ndarray):
            c = samples - float(samples.mean())
            return float(np.abs(c).max()), float(math.sqrt(float(np.dot(c, c)) / n))
        mean = sum(samples) / n
        peak = sq = 0.0
        for s in samples:
            d = s - mean
            a = -d if d < 0.0 else d
            if a > peak:
                peak = a
            sq += d * d
        return peak, math.sqrt(sq / n)

    def _below(self, peak: float, rms: float) -> bool:
        return (float(self.min_peak or 0.0) > 0.0 and peak < float(self.min_peak or 0.0)) or (self.min_rms > 0.0 and rms < self.min_rms)

    def check(self, pcm: bytes, sample_rate: int = SAMPLE_RATE) -> Tuple[bool, str, Any]:
        if sample_rate <= 0:
            raise ValueError("sample_rate 必须大于 0")
        samples = pcm16_to_float32(pcm)
        dur_s = len(samples) / float(sample_rate)
        if len(samples) == 0 or (self.min_duration_s > 0 and dur_s < self.min_duration_s):
            return False, "录音过短，请按住说完再松开", samples
        if (self.min_peak or 0.0) > 0.0 or self.min_rms > 0.0:
            peak, rms = self._peak_rms(samples)
            if self._below(peak, rms):
                return False, "未检测到有效人声（请检查麦克风）", samples
            if self.click_max_duration_s > 0 and dur_s < self.click_max_duration_s:
                edge_n = int(round(sample_rate * (self.click_edge_ms / 1000.0)))
                if len(samples) > 2 * edge_n:
                    mp, mr = self._peak_rms(samples[edge_n : len(samples) - edge_n])
                    if self._below(mp, mr):
                        return False, "未检测到有效人声（按键咔哒声已过滤）", samples
        return True, "", samples


def _terminate_proc(proc: Optional[subprocess.Popen]) -> None:
    if proc is None:
        return
    try:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                try:
                    proc.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    pass
    except OSError:
        pass
    finally:
        for pipe in (proc.stdout, proc.stderr):
            if pipe is not None:
                try:
                    pipe.close()
                except OSError:
                    pass
        with _ACTIVE_PROCS_LOCK:
            _ACTIVE_PROCS.discard(proc)


atexit.register(lambda: [_terminate_proc(p) for p in list(_ACTIVE_PROCS)])


def resolve_model_dir(model_dir: Optional[Union[str, Path]] = None) -> Path:
    if model_dir is not None and str(model_dir).strip():
        return Path(str(model_dir).strip()).expanduser()
    env_dir = os.environ.get(ENV_ASR_MODEL_DIR, "").strip()
    return Path(env_dir).expanduser() if env_dir else DEFAULT_ASR_MODEL_DIR


def pcm16_to_float32(pcm: bytes) -> Any:
    usable = len(pcm) - (len(pcm) % 2)
    if usable <= 0:
        return []
    np = _try_numpy()
    if np is not None:
        arr = np.frombuffer(pcm, dtype="<i2", count=usable // 2).astype(np.float32)
        arr *= 1.0 / 32768.0
        return arr
    samples = array.array("h")
    samples.frombytes(pcm[:usable])
    if sys.byteorder == "big":
        samples.byteswap()
    scale = 1.0 / 32768.0
    return [s * scale for s in samples]


class PTTRecorder:
    """按住说话录音器：优先 sounddevice，缺失自动回退 arecord，强制单次最长录音保护。"""

    def __init__(
        self,
        *,
        sample_rate: int = SAMPLE_RATE,
        channels: int = CHANNELS,
        max_duration_s: float = DEFAULT_MAX_DURATION_S,
        backend: str = "auto",
        arecord_path: Optional[str] = None,
    ) -> None:
        if sample_rate <= 0 or channels <= 0 or max_duration_s <= 0:
            raise ValueError("录音参数必须为正数")
        if backend not in ("auto", "sounddevice", "arecord"):
            raise ValueError(f"不支持的录音后端: {backend}")
        self.sample_rate = int(sample_rate)
        self.channels = int(channels)
        self.max_duration_s = float(max_duration_s)
        self._preferred = backend
        self._arecord_path = arecord_path
        raw_max = int(round(self.sample_rate * self.channels * 2 * self.max_duration_s))
        self._max_bytes = max(2, raw_max - (raw_max % 2))

        self._lock = threading.Lock()
        self._recording = False
        self._active_backend = ""
        self._timed_out = False
        self._chunks: deque[bytes] = deque()
        self._total_bytes = 0
        self._stream: Any = None
        self._proc: Optional[subprocess.Popen] = None
        self._reader: Optional[threading.Thread] = None
        self._timer: Optional[threading.Timer] = None
        self._sid = 0
        self._arecord_stderr = b""
        self._arecord_rc: Optional[int] = None

    @property
    def is_recording(self) -> bool:
        with self._lock:
            return self._recording

    @property
    def backend(self) -> str:
        with self._lock:
            return self._active_backend

    def _find_arecord(self) -> Optional[str]:
        if self._arecord_path:
            return self._arecord_path if os.access(self._arecord_path, os.X_OK) else None
        return shutil.which("arecord") or ("/usr/bin/arecord" if os.access("/usr/bin/arecord", os.X_OK) else None)

    def _append(self, data: bytes) -> bool:
        if not data:
            return True
        if not self._recording:
            return False
        rem = self._max_bytes - self._total_bytes
        if rem <= 0:
            self._timed_out = True
            return False
        if len(data) >= rem:
            self._chunks.append(data[:rem])
            self._total_bytes += rem
            self._timed_out = True
            return False
        self._chunks.append(data)
        self._total_bytes += len(data)
        return True

    def start(self) -> str:
        self.abort()
        with self._lock:
            self._sid += 1
            self._chunks.clear()
            self._total_bytes = 0
            self._timed_out = False
            self._arecord_stderr = b""
            self._arecord_rc = None

        sd = None
        if self._preferred in ("auto", "sounddevice"):
            try:
                sd = importlib.import_module("sounddevice")
            except (ImportError, OSError):
                sd = None
        if sd is not None:
            try:
                def _cb(indata, _f, _t, _s) -> None:
                    if not self._append(bytes(indata)):
                        stop_exc = getattr(sd, "CallbackStop", None)
                        if stop_exc is not None:
                            raise stop_exc()

                stream = sd.RawInputStream(samplerate=self.sample_rate, channels=self.channels, dtype="int16", callback=_cb)
                with self._lock:
                    self._recording = True
                    self._active_backend = "sounddevice"
                    self._stream = stream
                stream.start()
                self._arm_timer()
                return "sounddevice"
            except Exception as exc:
                self.abort()
                if self._preferred == "sounddevice":
                    raise ASRError(f"sounddevice 启动录音失败: {exc}") from exc
        elif self._preferred == "sounddevice":
            raise ASRError("未安装 sounddevice 或缺少 PortAudio")

        arecord = self._find_arecord()
        if not arecord:
            raise ASRError("未检测到可用录音后端（缺少 sounddevice 与 arecord）")
        try:
            proc = subprocess.Popen(
                [arecord, "-q", "-t", "raw", "-f", "S16_LE", "-r", str(self.sample_rate), "-c", str(self.channels)],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
        except OSError as exc:
            raise ASRError(f"启动 arecord 失败: {exc}") from exc
        with _ACTIVE_PROCS_LOCK:
            _ACTIVE_PROCS.add(proc)
        sid = self._sid

        def _read_loop() -> None:
            try:
                while proc.stdout is not None:
                    data = proc.stdout.read(4096)
                    if not data or not self._append(data):
                        if data:
                            _terminate_proc(proc)
                        break
            except (OSError, ValueError):
                pass
            finally:
                err_b = b""
                if proc.stderr is not None:
                    try:
                        err_b = proc.stderr.read()
                    except (OSError, ValueError):
                        pass
                rc = proc.poll()
                with self._lock:
                    if self._sid == sid:
                        self._arecord_stderr, self._arecord_rc = err_b, rc

        th = threading.Thread(target=_read_loop, daemon=True, name="ptt-arecord")
        with self._lock:
            self._recording = True
            self._active_backend = "arecord"
            self._proc = proc
            self._reader = th
        th.start()
        self._arm_timer()
        return "arecord"

    def _arm_timer(self) -> None:
        t = threading.Timer(self.max_duration_s, lambda: self._stop_backend(discard=False, consume=False))
        t.daemon = True
        with self._lock:
            self._timer = t
        t.start()

    def _stop_backend(self, *, discard: bool, consume: bool = True) -> bytes:
        with self._lock:
            timer, self._timer = self._timer, None
            stream, self._stream = self._stream, None
            proc, self._proc = self._proc, None
            reader, self._reader = self._reader, None
            self._recording = False
        if timer is not None:
            timer.cancel()
        if stream is not None:
            for fn in (stream.stop, stream.close):
                try:
                    fn()
                except Exception:
                    pass
        if proc is not None:
            _terminate_proc(proc)
        if reader is not None and reader.is_alive() and threading.current_thread() is not reader:
            reader.join(timeout=0.5)
        with self._lock:
            if discard:
                self._chunks.clear()
                self._total_bytes = 0
                return b""
            if not consume:
                return b""
            pcm = b"".join(self._chunks)
            self._chunks.clear()
            self._total_bytes = 0
            return pcm

    def stop(self) -> bytes:
        was_ar = self.backend == "arecord"
        pcm = self._stop_backend(discard=False)
        if was_ar and not pcm:
            with self._lock:
                rc, err = self._arecord_rc, self._arecord_stderr.decode("utf-8", errors="replace").strip()
            if rc not in (None, 0, -15, 143, -9, 137) and err:
                raise ASRError(f"arecord 录音失败 (rc={rc}): {err}")
        return pcm

    def abort(self) -> None:
        self._stop_backend(discard=True)


class LocalASR:
    """惰性加载 CPU SenseVoice-Small (int8) 离线语音识别器（provider='cpu'，零显存占用）。"""

    def __init__(
        self,
        model_dir: Optional[Union[str, Path]] = None,
        *,
        num_threads: int = 2,
        language: str = "auto",
        use_itn: bool = True,
        gate: Optional[AudioGate] = None,
    ) -> None:
        self.model_dir = resolve_model_dir(model_dir)
        self.num_threads = max(1, int(num_threads))
        self.language = str(language or "auto")
        self.use_itn = bool(use_itn)
        self.gate = gate or AudioGate()
        self._lock = threading.Lock()
        self._recognizer: Any = None

    @property
    def model_path(self) -> Path:
        return self.model_dir / MODEL_FILENAME

    @property
    def tokens_path(self) -> Path:
        return self.model_dir / TOKENS_FILENAME

    def _missing_msg(self) -> Optional[str]:
        missing = [p.name for p in (self.model_path, self.tokens_path) if not (p.is_file() and p.stat().st_size > 0)]
        if not missing:
            return None
        return f"未找到 SenseVoice 模型文件（{self.model_dir} 缺少 {', '.join(missing)}），请运行 ./tools/download-asr-model.sh"

    def availability(self) -> Tuple[bool, str]:
        if importlib.util.find_spec("sherpa_onnx") is None:
            return False, "未安装 sherpa-onnx（可选软依赖）"
        miss = self._missing_msg()
        return (False, miss) if miss else (True, f"SenseVoice-Small CPU 就绪 ({self.model_dir})")

    def _ensure_recognizer(self) -> Any:
        with self._lock:
            if self._recognizer is not None:
                return self._recognizer
            try:
                sherpa_onnx = importlib.import_module("sherpa_onnx")
            except (ImportError, OSError) as exc:
                raise ASRError("未安装 sherpa-onnx") from exc
            miss = self._missing_msg()
            if miss:
                raise ASRError(miss)
            try:
                self._recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
                    model=str(self.model_path),
                    tokens=str(self.tokens_path),
                    num_threads=self.num_threads,
                    use_itn=self.use_itn,
                    language=self.language,
                    provider="cpu",
                )
            except Exception as exc:
                raise ASRError(f"加载 SenseVoice 模型失败: {exc}") from exc
            return self._recognizer

    def warmup(self) -> Optional[float]:
        if not self.availability()[0]:
            return None
        t0 = time.monotonic()
        self._ensure_recognizer()
        return (time.monotonic() - t0) * 1000.0

    def transcribe_pcm16(
        self,
        pcm: bytes,
        sample_rate: int = SAMPLE_RATE,
        *,
        min_duration_s: Optional[float] = None,
        min_peak: Optional[float] = None,
        min_rms: Optional[float] = None,
    ) -> str:
        gate = self.gate
        if min_duration_s is not None or min_peak is not None or min_rms is not None:
            eff_peak = None if (min_peak is None and min_rms is not None and float(min_rms) <= 0.0) else (gate.min_peak if min_peak is None else float(min_peak))
            gate = replace(
                gate,
                min_duration_s=gate.min_duration_s if min_duration_s is None else float(min_duration_s),
                min_peak=eff_peak,
                min_rms=gate.min_rms if min_rms is None else float(min_rms),
            )
        ok, reject_msg, samples = gate.check(pcm, sample_rate=sample_rate)
        if not ok:
            raise AudioGateError(reject_msg)
        rec = self._ensure_recognizer()
        stream = rec.create_stream()
        stream.accept_waveform(int(sample_rate), samples)
        rec.decode_stream(stream)
        raw = str(getattr(getattr(stream, "result", None), "text", "") or "")
        return _TAG_RE.sub("", raw).strip()
