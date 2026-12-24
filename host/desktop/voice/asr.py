"""host/desktop/voice/asr.py — 本地 CPU 语音识别（SenseVoice-Small int8）与 PTT 录音（全软依赖）。

设计原则：
  - 严禁顶层硬导入 sounddevice / sherpa_onnx / numpy，缺依赖时绝不阻塞文本控车、Qt 启动或离线单测。
  - PTT 录音优先使用 sounddevice（16kHz 单声道 S16_LE 内存录制），缺失时自动回退系统 /usr/bin/arecord；
    强制单次最长录音保护（默认 10s），并在异常、急停、关闭或进程退出时彻底回收子进程。
  - 本地 ASR 延迟加载 sherpa_onnx，强制 provider="cpu"，零 GPU 显存占用（不与 Ollama 抢 Quadro P1000 4GB VRAM）。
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
from typing import Any, List, Optional, Tuple, Union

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
    """录音或本地 ASR 失败（携带可操作的安装/下载指引）。"""


class AudioGateError(ASRError):
    """音频前端质量门控拒答（过短、纯静音或按键咔哒声，0ms 拦截不送 ASR）。"""


@dataclass(frozen=True)
class AudioGate:
    """音频前端门控（去直流偏置 + RMS/Peak 双重门槛防单点毛刺；传入 min_rms=0 / min_duration_s=0 可按需旁路）。"""

    min_duration_s: float = 0.20
    min_peak: Optional[float] = None
    min_rms: float = 0.004
    click_max_duration_s: float = 0.35
    click_edge_ms: float = 30.0

    def __post_init__(self) -> None:
        if self.min_peak is None:
            eff_peak = 0.0 if self.min_rms <= 0 else 0.015
            object.__setattr__(self, "min_peak", eff_peak)
        else:
            object.__setattr__(self, "min_peak", float(self.min_peak))

    @staticmethod
    def _peak_rms(samples: Any) -> Tuple[float, float]:
        n = len(samples)
        if n == 0:
            return 0.0, 0.0
        np = _try_numpy()
        if np is not None and isinstance(samples, np.ndarray):
            centered = samples - float(samples.mean())
            peak = float(np.abs(centered).max())
            rms = float(math.sqrt(float(np.dot(centered, centered)) / n))
            return peak, rms
        mean = sum(samples) / n
        peak = 0.0
        sq_sum = 0.0
        for s in samples:
            d = s - mean
            a = -d if d < 0.0 else d
            if a > peak:
                peak = a
            sq_sum += d * d
        return peak, math.sqrt(sq_sum / n)

    def _below_threshold(self, peak: float, rms: float) -> bool:
        min_p = float(self.min_peak or 0.0)
        if min_p > 0.0 and peak < min_p:
            return True
        if self.min_rms > 0.0 and rms < self.min_rms:
            return True
        return False

    def check(self, pcm: bytes, sample_rate: int = SAMPLE_RATE) -> Tuple[bool, str, Any]:
        """校验 S16_LE PCM 质量，返回 (ok, reject_reason, float_samples)；有 numpy 时走向量化零拷贝。"""
        if sample_rate <= 0:
            raise ValueError("sample_rate 必须大于 0")
        usable = len(pcm) - (len(pcm) % 2)
        np = _try_numpy()
        if np is not None and usable > 0:
            arr = np.frombuffer(pcm, dtype="<i2", count=usable // 2).astype(np.float32)
            arr *= 1.0 / 32768.0
            samples: Any = arr
        else:
            samples = pcm16_to_float32(pcm)
        dur_s = len(samples) / float(sample_rate)
        if len(samples) == 0 or (self.min_duration_s > 0 and dur_s < self.min_duration_s):
            return False, "录音过短，请按住说完再松开", samples
        if (self.min_peak or 0.0) > 0.0 or self.min_rms > 0.0:
            peak, rms = self._peak_rms(samples)
            if self._below_threshold(peak, rms):
                return False, "未检测到有效人声（请检查麦克风）", samples
            if self.click_max_duration_s > 0 and dur_s < self.click_max_duration_s:
                edge_n = int(round(sample_rate * (self.click_edge_ms / 1000.0)))
                if len(samples) > 2 * edge_n:
                    mid_peak, mid_rms = self._peak_rms(samples[edge_n : len(samples) - edge_n])
                    if self._below_threshold(mid_peak, mid_rms):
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


def _cleanup_active_procs() -> None:
    with _ACTIVE_PROCS_LOCK:
        procs = list(_ACTIVE_PROCS)
    for proc in procs:
        _terminate_proc(proc)


atexit.register(_cleanup_active_procs)


def resolve_model_dir(model_dir: Optional[Union[str, Path]] = None) -> Path:
    """解析 SenseVoice 模型目录：显式参数 > CAR_ASR_MODEL_DIR > ~/.cache/tinygo-car/sense-voice。"""
    if model_dir is not None and str(model_dir).strip():
        return Path(str(model_dir).strip()).expanduser()
    env_dir = os.environ.get(ENV_ASR_MODEL_DIR, "").strip()
    if env_dir:
        return Path(env_dir).expanduser()
    return DEFAULT_ASR_MODEL_DIR


def pcm16_to_float32(pcm: bytes) -> Any:
    """将 S16_LE PCM 字节转为 [-1.0, 1.0] 浮点序列（有 numpy 时零拷贝向量化，无 numpy 时纯标准库回退）。"""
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
    """按住说话（PTT）录音器：优先 sounddevice 内存录制，缺失时自动回退系统 arecord。"""

    def __init__(
        self,
        *,
        sample_rate: int = SAMPLE_RATE,
        channels: int = CHANNELS,
        max_duration_s: float = DEFAULT_MAX_DURATION_S,
        backend: str = "auto",
        arecord_path: Optional[str] = None,
    ) -> None:
        if sample_rate <= 0:
            raise ValueError("sample_rate 必须大于 0")
        if channels <= 0:
            raise ValueError("channels 必须大于 0")
        if max_duration_s <= 0:
            raise ValueError("max_duration_s 必须大于 0")
        if backend not in ("auto", "sounddevice", "arecord"):
            raise ValueError(f"不支持的录音后端: {backend}")

        self.sample_rate = int(sample_rate)
        self.channels = int(channels)
        self.max_duration_s = float(max_duration_s)
        self._preferred_backend = backend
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
        self._reader_thread: Optional[threading.Thread] = None
        self._timer: Optional[threading.Timer] = None
        self._session_id = 0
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

    @property
    def timed_out(self) -> bool:
        with self._lock:
            return self._timed_out

    def _find_arecord(self) -> Optional[str]:
        if self._arecord_path:
            return self._arecord_path if os.access(self._arecord_path, os.X_OK) else None
        found = shutil.which("arecord")
        if found:
            return found
        if os.access("/usr/bin/arecord", os.X_OK):
            return "/usr/bin/arecord"
        return None

    def _try_import_sounddevice(self) -> Any:
        try:
            return importlib.import_module("sounddevice")
        except (ImportError, OSError):
            return None

    def _append_chunk(self, data: bytes) -> bool:
        """追加 PCM 块；达到最长录音字节上限时返回 False 表示应自动停录。"""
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
        """开始 PTT 录音，返回实际启用的后端名称（'sounddevice' 或 'arecord'）。"""
        self.abort()
        with self._lock:
            self._session_id += 1
            self._chunks.clear()
            self._total_bytes = 0
            self._timed_out = False
            self._arecord_stderr = b""
            self._arecord_rc = None

        sd = self._try_import_sounddevice() if self._preferred_backend in ("auto", "sounddevice") else None
        if sd is not None:
            try:
                self._start_sounddevice(sd)
                return "sounddevice"
            except Exception as exc:  # noqa: BLE001
                self.abort()
                if self._preferred_backend == "sounddevice":
                    raise ASRError(f"sounddevice 启动录音失败: {exc}") from exc
                # auto 模式下 sounddevice 打开失败时自动回退 arecord
        elif self._preferred_backend == "sounddevice":
            raise ASRError(
                "未安装 sounddevice 或缺少 PortAudio。请运行：pip install -r host/desktop/requirements-voice.txt"
            )

        arecord_bin = self._find_arecord()
        if not arecord_bin:
            raise ASRError(
                "未检测到可用录音后端（缺少 sounddevice 且未找到 /usr/bin/arecord）。"
                "请运行 pip install -r host/desktop/requirements-voice.txt 或 sudo apt install -y alsa-utils。"
            )
        self._start_arecord(arecord_bin)
        return "arecord"

    def _start_timer(self) -> None:
        timer = threading.Timer(self.max_duration_s, self._on_timeout)
        timer.daemon = True
        with self._lock:
            self._timer = timer
        timer.start()

    def _start_sounddevice(self, sd: Any) -> None:
        def _cb(indata, _frames, _time_info, _status) -> None:
            if not self._append_chunk(bytes(indata)):
                cb_stop = getattr(sd, "CallbackStop", None)
                if cb_stop is not None:
                    raise cb_stop()

        stream = sd.RawInputStream(
            samplerate=self.sample_rate,
            channels=self.channels,
            dtype="int16",
            callback=_cb,
        )
        with self._lock:
            self._recording = True
            self._active_backend = "sounddevice"
            self._stream = stream
        stream.start()
        self._start_timer()

    def _start_arecord(self, arecord_bin: str) -> None:
        cmd = [
            arecord_bin,
            "-q",
            "-t",
            "raw",
            "-f",
            "S16_LE",
            "-r",
            str(self.sample_rate),
            "-c",
            str(self.channels),
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
        except OSError as exc:
            raise ASRError(f"启动 arecord 失败: {exc}") from exc

        with _ACTIVE_PROCS_LOCK:
            _ACTIVE_PROCS.add(proc)

        with self._lock:
            sid = self._session_id

        def _reader() -> None:
            try:
                stdout = proc.stdout
                while stdout is not None:
                    data = stdout.read(4096)
                    if not data:
                        break
                    if not self._append_chunk(data):
                        _terminate_proc(proc)
                        break
            except (OSError, ValueError):
                pass
            finally:
                err_bytes = b""
                if proc.stderr is not None:
                    try:
                        err_bytes = proc.stderr.read()
                    except (OSError, ValueError):
                        pass
                rc = proc.poll()
                if rc is None:
                    try:
                        rc = proc.wait(timeout=0.2)
                    except (OSError, subprocess.TimeoutExpired):
                        rc = proc.poll()
                with self._lock:
                    if self._session_id == sid:
                        self._arecord_stderr = err_bytes
                        self._arecord_rc = rc

        th = threading.Thread(target=_reader, daemon=True, name="ptt-arecord-reader")
        with self._lock:
            self._recording = True
            self._active_backend = "arecord"
            self._proc = proc
            self._reader_thread = th
        th.start()
        self._start_timer()

    def _on_timeout(self) -> None:
        with self._lock:
            if not self._recording:
                return
            self._timed_out = True
        # 超时仅停硬件采集与子进程，保留已录得的 PCM 供用户松开按键调用 stop() 取走
        self._stop_backend(discard=False, consume=False)

    def _stop_backend(self, *, discard: bool, consume: bool = True) -> bytes:
        with self._lock:
            timer = self._timer
            self._timer = None
            stream = self._stream
            self._stream = None
            proc = self._proc
            self._proc = None
            reader = self._reader_thread
            self._reader_thread = None
            self._recording = False

        if timer is not None:
            timer.cancel()

        if stream is not None:
            try:
                stream.stop()
            except Exception:  # noqa: BLE001
                pass
            try:
                stream.close()
            except Exception:  # noqa: BLE001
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
        """停止录音并返回录得的 16kHz 单声道 S16_LE PCM 字节。"""
        was_arecord = self.backend == "arecord"
        pcm = self._stop_backend(discard=False)
        if was_arecord and not pcm:
            with self._lock:
                rc = self._arecord_rc
                stderr_txt = self._arecord_stderr.decode("utf-8", errors="replace").strip()
            if rc not in (None, 0, -15, 143, -9, 137) and stderr_txt:
                raise ASRError(f"arecord 录音失败 (rc={rc}): {stderr_txt}")
        return pcm

    def abort(self) -> None:
        """立即中止在途录音并丢弃缓存、回收子进程（供 Space 急停/关闭窗口调用）。"""
        self._stop_backend(discard=True)


class LocalASR:
    """基于 sherpa-onnx + SenseVoice-Small (int8) 的本地 CPU 离线语音识别器（全延迟导入）。"""

    def __init__(
        self,
        model_dir: Optional[Union[str, Path]] = None,
        *,
        num_threads: int = 2,
        language: str = "auto",
        use_itn: bool = True,
        gate: Optional[AudioGate] = None,
        min_duration_s: Optional[float] = None,
        min_peak: Optional[float] = None,
        min_rms: Optional[float] = None,
    ) -> None:
        self.model_dir = resolve_model_dir(model_dir)
        self.num_threads = max(1, int(num_threads))
        self.language = str(language or "auto")
        self.use_itn = bool(use_itn)
        base_gate = gate or AudioGate()
        overrides = {
            k: float(v)
            for k, v in (("min_duration_s", min_duration_s), ("min_peak", min_peak), ("min_rms", min_rms))
            if v is not None
        }
        self.gate = replace(base_gate, **overrides) if overrides else base_gate
        self._lock = threading.Lock()
        self._recognizer: Any = None

    @property
    def model_path(self) -> Path:
        return self.model_dir / MODEL_FILENAME

    @property
    def tokens_path(self) -> Path:
        return self.model_dir / TOKENS_FILENAME

    def _missing_model_msg(self) -> Optional[str]:
        missing = [p.name for p in (self.model_path, self.tokens_path) if not (p.is_file() and p.stat().st_size > 0)]
        if not missing:
            return None
        return (
            f"未找到 SenseVoice-Small (int8) 模型文件（{self.model_dir} 缺少 {', '.join(missing)}）。"
            f"请运行 ./scripts/download-asr-model.sh 下载，或通过 --asr-model-dir / {ENV_ASR_MODEL_DIR} 指定目录。"
        )

    def availability(self) -> Tuple[bool, str]:
        """无副作用探测依赖与模型是否就绪（绝不导入 sherpa_onnx）。"""
        if importlib.util.find_spec("sherpa_onnx") is None:
            return False, "未安装本地语音识别依赖 sherpa-onnx，请运行：pip install -r host/desktop/requirements-voice.txt"
        miss_msg = self._missing_model_msg()
        if miss_msg is not None:
            return False, miss_msg
        return True, f"SenseVoice-Small CPU 就绪 ({self.model_dir})"

    def _ensure_recognizer(self) -> Any:
        with self._lock:
            if self._recognizer is not None:
                return self._recognizer

            try:
                sherpa_onnx = importlib.import_module("sherpa_onnx")
            except (ImportError, OSError) as exc:
                raise ASRError(
                    "未安装本地语音识别依赖 sherpa-onnx。请运行：pip install -r host/desktop/requirements-voice.txt"
                ) from exc

            miss_msg = self._missing_model_msg()
            if miss_msg is not None:
                raise ASRError(miss_msg)

            try:
                # 强制 provider="cpu"，绝不抢占 Quadro P1000 4GB 显存
                self._recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
                    model=str(self.model_path),
                    tokens=str(self.tokens_path),
                    num_threads=self.num_threads,
                    use_itn=self.use_itn,
                    language=self.language,
                    provider="cpu",
                )
            except Exception as exc:  # noqa: BLE001
                raise ASRError(f"加载 SenseVoice 模型失败: {exc}") from exc
            return self._recognizer

    def warmup(self) -> Optional[float]:
        """仅当 sherpa_onnx 与模型文件就绪时预加载 CPU 识别器，返回耗时(ms)；缺失依赖/模型静默返回 None。"""
        ok, _ = self.availability()
        if not ok:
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
        """将 16kHz 单声道 S16_LE PCM 字节经音频门控后识别为中文/中英混合文本。"""
        if sample_rate <= 0:
            raise ValueError("sample_rate 必须大于 0")
        gate = self.gate
        if min_duration_s is not None or min_peak is not None or min_rms is not None:
            eff_peak = (
                None
                if (min_peak is None and min_rms is not None and float(min_rms) <= 0.0)
                else (gate.min_peak if min_peak is None else float(min_peak))
            )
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
