"""host/desktop/ui/voice_bar.py — 从主窗体解耦的独立可选语音状态栏插件（仅限 Qt 主线程，软依赖 voice 包）。

功能与红线：
  - 内含指令输入框、发送、按住说话 (V)、取消、自动武装、语音播报 (TTS) 开关与 3 段管线追踪条；
  - V 键按住说话 5 重焦点防呆：① 非文本/数值输入框 ② 仅无修饰键 ③ 忽略按键自动连发 ④ Space 急停抢占 ⑤ 失焦/切窗中止；
  - 按下 PTT 不中断在途语音动作队列，仅在新有效写指令校验通过后才切换；
  - 主窗体仅通过本插件的公共方法通信，语音模块完全可选且不污染主窗体代码。
"""
from __future__ import annotations

from typing import Any, Callable, Optional

from ui.qt_compat import (
    EV_KEY_PRESS,
    EV_KEY_RELEASE,
    KEY,
    NoFocus,
    NoModifier,
    QtWidgets,
)


def _set_label_cached(lbl: QtWidgets.QLabel, text: str, style: Optional[str] = None) -> None:
    if lbl.text() != text:
        lbl.setText(text)
    if style is not None and lbl.styleSheet() != style:
        lbl.setStyleSheet(style)


class VoiceBarPlugin(QtWidgets.QWidget):
    """独立可选语音/文本控车条插件（含 3 段管线追踪条与 V 键 PTT 5 重防呆）。"""

    def __init__(
        self,
        controller: Any,
        *,
        on_before_ptt: Optional[Callable[[], None]] = None,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.controller = controller
        self._on_before_ptt = on_before_ptt
        self._ptt_key_down = False
        self._last_voice_seq = -1
        self._trace_active = False

        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(4)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        self.btn_toggle = QtWidgets.QPushButton("指令条 ▾")
        self.btn_toggle.setCheckable(True)
        self.btn_toggle.setChecked(True)
        self.btn_toggle.setFocusPolicy(NoFocus)
        self.btn_toggle.setFixedWidth(74)
        self.btn_toggle.setToolTip("展开或折叠语音/文本控车指令条")
        self.btn_toggle.clicked.connect(self._on_toggle)
        row.addWidget(self.btn_toggle)

        self.bar_body = QtWidgets.QWidget()
        vb = QtWidgets.QHBoxLayout(self.bar_body)
        vb.setContentsMargins(0, 0, 0, 0)
        vb.setSpacing(6)

        self.ed_input = QtWidgets.QLineEdit()
        self.ed_input.setPlaceholderText("输入中文控车指令（如：往前走两秒、原地左转90度、云台抬头20度；回车发送，Esc 退焦点）")
        self.ed_input.returnPressed.connect(self.submit_input)

        self.btn_send = QtWidgets.QPushButton("发送")
        self.btn_send.setObjectName("btnPrimary")
        self.btn_send.setFocusPolicy(NoFocus)
        self.btn_send.setToolTip("提交指令至本地 0ms 规则快通道 / Ollama 规划器")
        self.btn_send.clicked.connect(self.submit_input)

        self.btn_ptt = QtWidgets.QPushButton("按住说话 (V)")
        self.btn_ptt.setFocusPolicy(NoFocus)
        self.btn_ptt.setToolTip("按住按钮或键盘 V 键开始本地 CPU 麦克风录音（最长 10s），松开转写并执行；不中断在途队列")
        self.btn_ptt.pressed.connect(self.press_ptt)
        self.btn_ptt.released.connect(self.release_ptt)

        self.btn_cancel = QtWidgets.QPushButton("取消")
        self.btn_cancel.setFocusPolicy(NoFocus)
        self.btn_cancel.setEnabled(False)
        self.btn_cancel.setToolTip("立即取消在途录音、识别、解析或动作队列")
        self.btn_cancel.clicked.connect(self.cancel_all)

        self.chk_auto_arm = QtWidgets.QCheckBox("自动武装")
        self.chk_auto_arm.setFocusPolicy(NoFocus)
        self.chk_auto_arm.setChecked(bool(getattr(controller, "auto_arm", False)))
        self.chk_auto_arm.setToolTip("勾选后收到移动指令且未武装时自动 Offboard+Arm（默认关闭防误动）")
        self.chk_auto_arm.toggled.connect(controller.set_auto_arm)

        self.chk_tts = QtWidgets.QCheckBox("语音播报")
        self.chk_tts.setFocusPolicy(NoFocus)
        self.chk_tts.setChecked(bool(getattr(getattr(controller, "feedback", None), "tts_enabled", False)))
        self.chk_tts.setToolTip("开启离线 TTS 播报（默认关闭；仅播报查询答案与拒答/中止原因）")
        self.chk_tts.toggled.connect(controller.set_tts_enabled)

        self.lbl_status = QtWidgets.QLabel("预演就绪" if getattr(controller, "dry_run", False) else "就绪")
        self.lbl_status.setStyleSheet("color: #94a3b8; font-size: 12px;")
        self.lbl_status.setMinimumWidth(200)

        vb.addWidget(self.ed_input, 3)
        vb.addWidget(self.btn_send)
        vb.addWidget(self.btn_ptt)
        vb.addWidget(self.btn_cancel)
        vb.addWidget(self.chk_auto_arm)
        vb.addWidget(self.chk_tts)
        vb.addWidget(self.lbl_status, 2)
        row.addWidget(self.bar_body, 1)
        root.addLayout(row)

        # 3 段语音管线追踪条（输入/归一化 | 路由/计划 | 执行/结果）
        self.trace_bar = QtWidgets.QWidget()
        self.trace_bar.setFixedHeight(22)
        vtb = QtWidgets.QHBoxLayout(self.trace_bar)
        vtb.setContentsMargins(80, 0, 2, 0)
        vtb.setSpacing(8)
        self.lbl_stage_in = QtWidgets.QLabel("")
        self.lbl_stage_in.setStyleSheet("color: #cbd5e1; font-size: 11px;")
        self.lbl_stage_route = QtWidgets.QLabel("")
        self.lbl_stage_route.setStyleSheet("color: #93c5fd; font-size: 11px;")
        self.lbl_stage_exec = QtWidgets.QLabel("")
        self.lbl_stage_exec.setStyleSheet("color: #94a3b8; font-size: 11px;")
        vtb.addWidget(self.lbl_stage_in, 2)
        vtb.addWidget(self.lbl_stage_route, 2)
        vtb.addWidget(self.lbl_stage_exec, 3)
        self.trace_bar.setVisible(False)
        root.addWidget(self.trace_bar)

    @property
    def ptt_key_down(self) -> bool:
        return self._ptt_key_down

    def _on_toggle(self) -> None:
        show = self.btn_toggle.isChecked()
        self.bar_body.setVisible(show)
        self.trace_bar.setVisible(show and self._trace_active)
        self.btn_toggle.setText("指令条 ▾" if show else "指令条 ▸")

    def submit_input(self) -> None:
        text = self.ed_input.text().strip()
        if not text:
            return
        self.ed_input.clear()
        self.ed_input.clearFocus()
        self.controller.submit_text(text)

    def press_ptt(self) -> bool:
        if self._on_before_ptt is not None:
            self._on_before_ptt()
        return bool(self.controller.start_ptt())

    def release_ptt(self) -> bool:
        return bool(self.controller.stop_ptt_and_submit())

    def abort_ptt(self) -> None:
        """中止在途 PTT 录音（不中断在途语音动作队列）。"""
        self._ptt_key_down = False
        self.controller.abort_ptt()

    def cancel_all(self, *, zero_drive: bool = True, reason: str = "已取消语音队列") -> None:
        self._ptt_key_down = False
        self.controller.cancel_all(zero_drive=zero_drive, reason=reason)

    def handle_focus_or_deactivate(self, target: Any, *, window_active: bool) -> None:
        """焦点进入输入框或窗口失活时立即中止 V 键 PTT。"""
        if not self._ptt_key_down:
            return
        if (
            not window_active
            or target is None
            or isinstance(target, (QtWidgets.QAbstractSpinBox, QtWidgets.QLineEdit))
        ):
            self.abort_ptt()

    def handle_v_key(self, ev: Any, *, in_input: bool) -> Optional[bool]:
        """处理键盘 V 键按住说话（5 重焦点防呆）。返回 True/False 表示消费与否，None 表示非 V 键。"""
        if ev.key() != KEY["Key_V"]:
            return None
        if in_input:
            return False
        et = ev.type()
        if et == EV_KEY_PRESS:
            if ev.modifiers() != NoModifier:
                return False
            if ev.isAutoRepeat():
                return True
            if not self._ptt_key_down and self.press_ptt():
                self._ptt_key_down = True
            return True
        if et == EV_KEY_RELEASE:
            if ev.isAutoRepeat():
                return bool(self._ptt_key_down)
            if self._ptt_key_down:
                self._ptt_key_down = False
                self.release_ptt()
                return True
            return False
        return None

    def refresh(self, *, window_active: bool) -> None:
        """主线程按 voice status seq 增量刷新状态与 3 段管线追踪条（无变化零重绘）。"""
        if self._ptt_key_down and not window_active:
            self.abort_ptt()
        vs = self.controller.status_snapshot()
        if vs["seq"] == self._last_voice_seq:
            return
        self._last_voice_seq = vs["seq"]

        st_key = str(vs.get("state") or "idle")
        src = str(vs.get("source") or "")
        ms_val = float(vs.get("latency_ms", 0.0) or 0.0)
        ms_tag = f" ({ms_val:.0f}ms)" if ms_val > 0 else (" (0ms)" if src == "fastpath" else "")
        v_color = {
            "done": "#6ee7b7",
            "recording": "#f87171",
            "transcribing": "#60a5fa",
            "planning": "#93c5fd",
            "running": "#38bdf8",
            "rejected": "#fcd34d",
            "aborted": "#fcd34d",
            "cancelled": "#fcd34d",
            "error": "#fca5a5",
        }.get(st_key, "#94a3b8")

        _set_label_cached(self.lbl_status, f"{vs['reply']}{ms_tag}", f"color: {v_color}; font-size: 12px;")
        self.lbl_status.setToolTip(f"{vs['text']} -> {vs['reply']}" if vs.get("text") else str(vs.get("reply") or ""))
        self.btn_cancel.setEnabled(bool(vs.get("running")))

        tts_val = bool(vs.get("tts_enabled", False))
        if self.chk_tts.isChecked() != tts_val:
            self.chk_tts.blockSignals(True)
            self.chk_tts.setChecked(tts_val)
            self.chk_tts.blockSignals(False)

        if vs.get("recording"):
            ptt_txt = "松开识别…"
            ptt_sty = "background-color: #b91c1c; color: #ffffff; border: 1px solid #f87171; font-weight: 700;"
        elif st_key == "transcribing":
            ptt_txt = "识别中…"
            ptt_sty = "background-color: #1d4ed8; color: #ffffff; border: 1px solid #60a5fa;"
        else:
            ptt_txt, ptt_sty = "按住说话 (V)", ""
        if self.btn_ptt.text() != ptt_txt:
            self.btn_ptt.setText(ptt_txt)
        if self.btn_ptt.styleSheet() != ptt_sty:
            self.btn_ptt.setStyleSheet(ptt_sty)

        raw_t = str(vs.get("raw_text") or vs.get("text") or "")
        norm_t = str(vs.get("norm_text") or "")
        plan_sum = str(vs.get("plan_summary") or "")
        step_prog = str(vs.get("step_progress") or "")
        self._trace_active = (st_key != "idle") or bool(raw_t)

        if self._trace_active:
            icon = "🎤" if vs.get("input_via") == "mic" else "⌨"
            if raw_t and norm_t and norm_t != raw_t:
                in_txt, in_sty = f'{icon} "{raw_t}" → "{norm_t}"', "color: #fbbf24; font-size: 11px; font-weight: 600;"
            elif raw_t:
                in_txt, in_sty = f'{icon} "{raw_t}"', "color: #cbd5e1; font-size: 11px;"
            elif st_key == "recording":
                in_txt, in_sty = "🎤 录音中…", "color: #f87171; font-size: 11px;"
            elif st_key == "transcribing":
                in_txt, in_sty = "🎤 识别中…", "color: #60a5fa; font-size: 11px;"
            else:
                in_txt, in_sty = f"{icon} —", "color: #64748b; font-size: 11px;"
            _set_label_cached(self.lbl_stage_in, in_txt, in_sty)

            route_tag = {
                "fastpath": "[RULE 0ms]",
                "llm": f"[LLM {ms_val:.0f}ms]" if ms_val > 0 else "[LLM …]",
                "gate": "[GATE 0ms]",
                "local": "[GATE 0ms]",
                "asr": f"[ASR {ms_val:.0f}ms]" if ms_val > 0 else "[ASR]",
            }.get(src, "")
            self.lbl_stage_route.setText(f"{route_tag} {plan_sum}".strip())

            exec_txt = (
                (f"执行中 [{step_prog}]" if step_prog else vs["reply"])
                if st_key == "running"
                else f"✔ {vs['reply']}"
                if st_key == "done"
                else f"⚠ {vs['reply']}"
                if st_key in ("rejected", "aborted", "cancelled", "error")
                else vs["reply"]
            )
            _set_label_cached(self.lbl_stage_exec, exec_txt, f"color: {v_color}; font-size: 11px;")

        self.trace_bar.setVisible(self.btn_toggle.isChecked() and self._trace_active)
