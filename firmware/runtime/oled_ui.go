//go:build tinygo

// 本文件实现 OLED 129B 单页 DMA 零饥饿调度器（方案 A）与零堆分配 8 行仪表盘渲染：
//   - 每 250ms 仅在 RAM 单缓冲内重绘 8 行像素（零 I2C 占用）并置位 pendingPages = 0xFF；
//   - 每 20ms MPU 2B 突发读完、执行器写完后，紧接发起 1 页 oled.FlushPageAsync(page)；
//   - 单页 129B DMA 耗时仅 2.90 ms ≪ 19 ms 空窗，彻底消除 23.06 ms 全屏 DMA 必遭 20 ms MPU 截断的饥饿问题。
package runtime

import (
	"github.com/zombie-k/tinygo/firmware/control"
	"github.com/zombie-k/tinygo/firmware/driver/oled"
	"github.com/zombie-k/tinygo/pkg/textfmt"
)

// DisplayScheduler 管理 129B 单页 DMA 错峰调度与超时防挂死看门狗。
type DisplayScheduler struct {
	Dev          *oled.Device
	OK           bool
	fails        uint8
	pendingPages uint8 // bit0..7 对应待刷新的 8 个 Page
	nextPage     uint8 // 轮询页指针 0..7
	dmaInFlight  bool
	hasDrawn     bool
	lastDrawMs   uint32
	dmaStartMs   uint32
	retryAfterMs uint32 // 连续失败退避恢复时间窗（避免瞬态总线异常永久关闭 OLED）
}

// Init 绑定已初始化的 SSD1306 OLED 设备。
func (s *DisplayScheduler) Init(dev *oled.Device) {
	s.Dev = dev
	s.OK = dev != nil
	s.fails = 0
	s.pendingPages = 0
	s.nextPage = 0
	s.dmaInFlight = false
	s.hasDrawn = false
	s.retryAfterMs = 0
}

// ServiceWatchdog 检查在途单页 DMA 是否完成或超时，并在退避窗口到期后自动恢复 OLED；每拍调用一次。
func (s *DisplayScheduler) ServiceWatchdog(nowMs, dmaAbortMs uint32) {
	if s.Dev == nil {
		return
	}
	if !s.OK {
		if int32(nowMs-s.retryAfterMs) >= 0 {
			s.OK = true
			s.fails = 0
			s.pendingPages = 0xFF
		}
		return
	}
	if !s.dmaInFlight {
		return
	}
	if !s.Dev.Busy() {
		s.dmaInFlight = false
		s.fails = 0
		return
	}
	if nowMs-s.dmaStartMs >= dmaAbortMs {
		oled.AbortDMA()
		s.dmaInFlight = false
		s.recordFail(nowMs)
	}
}

// ShouldRedraw 在到达 250ms 周期且上一页 DMA 已空闲时返回 true，通知调用方重绘 RAM 显存。
func (s *DisplayScheduler) ShouldRedraw(nowMs, drawIntervalMs uint32, allow bool) bool {
	if !allow || !s.OK || s.Dev == nil || s.Dev.Busy() {
		return false
	}
	if !s.hasDrawn || nowMs-s.lastDrawMs >= drawIntervalMs {
		s.lastDrawMs = nowMs
		s.hasDrawn = true
		s.pendingPages = 0xFF
		return true
	}
	return false
}

// FlushOnePageAfterMPU 在 20ms MPU 突发读与执行器写入结束后调用，
// 利用长达 ~19ms 的 I2C1 空窗发起 1 页 129B 单页 DMA（2.90 ms 完结，零抢占）。
func (s *DisplayScheduler) FlushOnePageAfterMPU(nowMs uint32, allow bool) {
	if !allow || !s.OK || s.Dev == nil || s.pendingPages == 0 || s.Dev.Busy() {
		return
	}
	for i := uint8(0); i < oled.PAGES; i++ {
		page := (s.nextPage + i) & (oled.PAGES - 1)
		if s.pendingPages&(1<<page) == 0 {
			continue
		}
		if s.Dev.FlushPageAsync(page) {
			s.pendingPages &^= 1 << page
			s.nextPage = (page + 1) & (oled.PAGES - 1)
			s.dmaStartMs = nowMs
			s.dmaInFlight = true
			return
		}
		if !s.Dev.Busy() {
			s.recordFail(nowMs)
		}
		return
	}
}

func (s *DisplayScheduler) recordFail(nowMs uint32) {
	if s.fails < 255 {
		s.fails++
		if s.fails >= 5 {
			s.OK = false
			s.retryAfterMs = nowMs + 1000
		}
	}
}

// DrawOLED 渲染双车统一 8 行状态仪表盘（静态行缓冲、零堆分配、noinline 护 4KB 栈）。
//
//go:noinline
func DrawOLED(caps control.Caps, d *oled.Device, st *control.State, spec *AppSpec, p *Peripherals) {
	d.Clear()
	in := &p.LastInputs
	frame := p.LastFrame

	line := p.oledBuf[:0]
	line = append(line, spec.Name...)
	line = append(line, ' ')
	line = append(line, ModeName(st.Mode)...)
	line = append(line, ' ')
	line = append(line, ArmedName(st.Armed)...)
	d.ShowLineBytes(0, line)

	line = p.oledBuf[:0]
	line = append(line, "D:"...)
	line = AppendDistance(line, in)
	line = append(line, " IR:"...)
	line = AppendBit(line, in.IRLeft)
	line = AppendBit(line, in.IRRight)
	if caps&control.CAP_IMU != 0 {
		line = append(line, " Y:"...)
		line = textfmt.AppendInt32(line, in.YawCentiDeg/100)
	}
	d.ShowLineBytes(1, line)

	line = p.oledBuf[:0]
	line = append(line, "Thr:"...)
	line = textfmt.AppendInt32(line, int32(frame.Throttle))
	line = append(line, " Trn:"...)
	line = textfmt.AppendInt32(line, int32(frame.Turn))
	if caps&control.CAP_STEER_SERVO != 0 {
		if st.Steer == control.STEER_ACKERMANN {
			line = append(line, " AK"...)
		} else {
			line = append(line, " AR"...)
		}
	}
	d.ShowLineBytes(2, line)

	line = p.oledBuf[:0]
	line = append(line, "Lv:"...)
	line = textfmt.AppendInt32(line, int32(st.Level))
	if caps&control.CAP_LINE != 0 {
		line = append(line, " T:"...)
		line = AppendLine(line, in.Line)
		line = append(line, " E:"...)
		line = textfmt.AppendInt32(line, st.Line.LastError)
	}
	d.ShowLineBytes(3, line)

	line = p.oledBuf[:0]
	if caps&control.CAP_GIMBAL != 0 {
		line = append(line, "Gim P:"...)
		line = textfmt.AppendInt32(line, int32(st.Gimbal.CurPitch))
		line = append(line, " Y:"...)
		line = textfmt.AppendInt32(line, int32(st.Gimbal.CurYaw))
		line = append(line, " S:"...)
	} else {
		line = append(line, "Son:"...)
	}
	line = textfmt.AppendInt32(line, int32(p.SonarSrv.LastAngle))
	d.ShowLineBytes(4, line)

	line = p.oledBuf[:0]
	line = append(line, "Enc L:"...)
	if caps&control.CAP_ENCODERS != 0 {
		line = textfmt.AppendInt32(line, int32(p.Enc.CPSL))
		line = append(line, " R:"...)
		line = textfmt.AppendInt32(line, int32(p.Enc.CPSR))
	} else {
		line = append(line, "0 R:0"...)
	}
	d.ShowLineBytes(5, line)

	line = p.oledBuf[:0]
	line = append(line, "Av:"...)
	line = append(line, AvoidName(st.Avoid.Phase)...)
	line = append(line, " P:"...)
	line = AppendBit(line, p.PS2.Online())
	line = append(line, " I:"...)
	line = AppendBit(line, in.IMUOK)
	line = append(line, " M:"...)
	line = textfmt.AppendUint32(line, uint32(st.Maneuver.Status))
	d.ShowLineBytes(6, line)

	line = p.oledBuf[:0]
	line = append(line, spec.Version...)
	line = append(line, ' ')
	line = append(line, ReasonName(st.Reason)...)
	line = append(line, " CL:"...)
	line = AppendBit(line, st.Speed.Enabled())
	d.ShowLineBytes(7, line)
}
