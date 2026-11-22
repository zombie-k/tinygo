package car

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/pid"
)

/*
================================================================================
控制辅助速查表（先看这里）
================================================================================
一、DriveAllowed(ready, conn, mode, stopOnLinkLoss)
--------------------------------------------------------------------------------
ready  conn  mode        stopOnLinkLoss  允许驱动？
  0     x    任意             x            否（未使能）
  1     x    Link             x            是（Link 由 500ms 超时单独管理）
  1     0    Manual           x            否（手动必须连着 PS2）
  1     0    Tracker/Auto     1            否（失联停车）
  1     0    Tracker/Auto     0            是（允许自主继续）
  1     1    任意             x            是
--------------------------------------------------------------------------------
二、LinkExpired(now, last, timeout)
--------------------------------------------------------------------------------
  now - last > timeout  →  true（严格大于；恰好等于不算超时）
  last 为零值且 now 很大  →  true（重启后首次判定立即超时）
--------------------------------------------------------------------------------
三、循迹转向
--------------------------------------------------------------------------------
  err = 5 路循迹加权误差（左正右负，约 -200..200）
  raw = PID.Compute(target=0, current=err) / 1000
  maxTurn = clamp(level × TurnPerLevel, MaxTurnMin, MaxTurnMax)
  turn = clamp(raw, -maxTurn, +maxTurn)
  说明：target=0、current=err ⇒ PID 内部误差 = -err，形成负反馈。
--------------------------------------------------------------------------------
四、偏航转向/到角
--------------------------------------------------------------------------------
  YawTurn(errorCentiDeg, gainP) = clamp(error × gainP / 100, -100, +100)
  YawReached(delta, target, tolerance, left)：
      右转：delta ≥ target - tolerance
      左转：delta ≤ -(target - tolerance)
  约定右转为正；IMU 符号不一致时在 config.go 调整 YawSign。
================================================================================
*/

// ===========================================================================
// 循迹 PID 与偏航转向
// ===========================================================================

// PIDConfig 是循迹 PID 的默认参数，系数按惯例放大 1000 倍存储。
// Kp/Ki/Kd 分别是比例、积分、微分增益；MaxIntegral 是积分限幅
// （抗饱和），防止长时间大误差把积分项推到天文数字。
type PIDConfig struct {
	Kp, Ki, Kd  int32
	MaxIntegral int32
}

// TrackerConfig 描述循迹转向的限幅策略。
// MaxTurnMin/MaxTurnMax 限定转向输出的动态范围，TurnPerLevel 是
// 每 1% 速度等级允许的额外转向量。
type TrackerConfig struct {
	MaxTurnMin   int16
	MaxTurnMax   int16
	TurnPerLevel int16
	PID          PIDConfig
}

// TrackerTurn 计算循迹转向量。err 为五路循迹误差（约 -200..200）。
//
// 控制结构：
//   - PID 的 target 固定为 0，current 传入 err，因此 pid.Compute 内部
//     计算的误差是 (0-err)=-err。控制目标就是“让循迹误差回到 0”。
//   - 所以 err>0 会产生负输出（左转），err<0 会产生正输出（右转），
//     形成负反馈闭环；传感器正方向由安装/标定决定。
//   - PID 输出放大了 1000 倍，除以 1000 后夹紧到 -100..100。
//   - ctrl 是调用方持有的有状态控制器，跨周期保留历史误差和积分；
//     需要重新开始时由调用方调用 ctrl.Reset()。
//
// 动态限幅：maxTurn = level*TurnPerLevel，再夹到
// [MaxTurnMin, MaxTurnMax]。
//   - level 越大（车速越快），允许的转向量越大，因为高速时同样的
//     路径曲率需要更大的转向执行量；
//   - MaxTurnMin 保证低速时仍有最低转向权限（克服静摩擦、避免
//     “给油不转”），level=0 时不会退化成完全不能转向；
//   - MaxTurnMax 防止高速/大误差时转向过猛导致甩尾或震荡。
//
// 最后把 PID 转向夹到 ±maxTurn，输出范围仍受 Clamp100 约束。
func TrackerTurn(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) int16 {
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	turn := Clamp100(ctrl.Compute(0, err) / 1000)

	maxTurn := int16(int32(level) * int32(cfg.TurnPerLevel))
	if maxTurn < cfg.MaxTurnMin {
		maxTurn = cfg.MaxTurnMin
	}
	if maxTurn > cfg.MaxTurnMax {
		maxTurn = cfg.MaxTurnMax
	}
	if turn > maxTurn {
		turn = maxTurn
	}
	if turn < -maxTurn {
		turn = -maxTurn
	}
	return turn
}

// YawTurn 根据偏航误差计算转向量，gainP 一般取 2..5。
//
// 比例控制公式：turn = err(0.01°)*gainP/100 = err(°)*gainP。
// 除以 100 把 centi-degree 换算成“度”，再乘增益。
// 按全包约定右转为正，因此正误差输出正转向。
// 这里只用 P 项而不引入积分：偏航是短时动作，积分会带来过冲；
// 是否到位由 YawReached 的容差判断，而不是靠控制器自身收敛。
// 结果夹紧到 ±100；gainP=0 时输出恒为 0（可用于测试或禁用）。
func YawTurn(errorCentiDeg, gainP int32) int16 {
	return Clamp100(errorCentiDeg * gainP / 100)
}

// YawReached 判断偏航增量是否达到目标角度。
// 约定右转为正；left=true 时检查负方向。
//
// 设 threshold = target - tolerance（容差为负时按 0 处理，threshold
// 小于 0 时也夹到 0）：
//   - 右转：delta 为正，达到 delta >=  threshold 即算到位；
//   - 左转：delta 为负，达到 delta <= -threshold 即算到位。
//
// 采用 >=/<= 而非严格大于：正好落在容差边界时也算完成。例如
// target=9000、tolerance=500 时，右转 delta=8500 即返回 true，
// 8499 则返回 false。
func YawReached(deltaCentiDeg, targetCentiDeg, toleranceCentiDeg int32, left bool) bool {
	if toleranceCentiDeg < 0 {
		toleranceCentiDeg = 0
	}
	threshold := targetCentiDeg - toleranceCentiDeg
	if threshold < 0 {
		threshold = 0
	}
	if left {
		return deltaCentiDeg <= -threshold
	}
	return deltaCentiDeg >= threshold
}

// ===========================================================================
// 链路/安全联锁
// ===========================================================================

// DriveAllowed 判断当前状态是否允许输出驱动。
// 规则：ready=false 一律禁止；Link 模式允许（UART 保活不依赖 PS2）；
// Manual 必须连接 PS2；Tracker/Auto 在 StopOnLinkLoss=true 时也必须连接 PS2。
// 其他内部模式返回 true，由 control 的 default 分支兜底停车。
//
// 真值表（ready=true 时）：
//
//	mode      conn=false          conn=true
//	Link      true                true
//	Manual    false               true
//	Tracker   !stopOnLinkLoss     true
//	Auto      !stopOnLinkLoss     true
//	其他      true                true
//
// 设计意图：Link 模式的控制权来自 UART 命令，命令自身有 LinkExpired
// 超时保护，不能因为没插 PS2 手柄就停车；Manual 没有其他保活机制，
// 失去手柄必须立即停车；Tracker/Auto 默认可以脱手柄自主运行，但可
// 配置为链路丢失即停。
func DriveAllowed(ready, conn bool, mode Mode, stopOnLinkLoss bool) bool {
	if !ready {
		return false
	}
	if mode == ModeLink {
		return true
	}
	if !conn {
		if mode == ModeManual {
			return false
		}
		if (mode == ModeTracker || mode == ModeAuto) && stopOnLinkLoss {
			return false
		}
	}
	return true
}

// LinkExpired 判断 Link 控制命令是否已超过 timeout 未刷新。
// last 为零值（从未收到命令）时视为已过期。
//
// 边界使用严格大于：now-last == timeout 时仍算有效，只有真正超过
// timeout 才过期。这样采样周期抖动时不会因为恰好落在边界而误停车；
// 代价是最坏情况下多保持一个控制周期的旧命令。
func LinkExpired(now, last time.Time, timeout time.Duration) bool {
	if last.IsZero() {
		return true
	}
	return now.Sub(last) > timeout
}
