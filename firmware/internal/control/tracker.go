// 本文件把循迹误差转成转向命令：PID 输出先除回 1000，
// 再按速度档限制转向权限：上限 = clamp(level*2, 30, 100)。
// level 越高转弯权限越大，但下限 30 保证慢速也能回线。
package control

// TrackerTurn 将循迹误差转为转向命令 [-100,100]。
// PID 输出按 ×1000 约定计算后除以 1000；转向权限随速度增长（level*2），
// 但被限制在 [30,100]，最后把输出夹到 ±maxTurn。
// cfg 目前不参与计算，保留该参数以便两种车型共用统一调用签名。
func TrackerTurn(err int32, level int16, pid *PID, cfg Config) int16 {
	raw := pid.ComputeError(err) / 1000

	maxTurn := int32(level) * 2
	if maxTurn < 30 {
		maxTurn = 30
	}
	if maxTurn > 100 {
		maxTurn = 100
	}

	if raw > maxTurn {
		raw = maxTurn
	} else if raw < -maxTurn {
		raw = -maxTurn
	}
	return int16(raw)
}
