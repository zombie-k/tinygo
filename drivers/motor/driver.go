// Package motor 定义与具体 H 桥芯片无关的双电机驱动接口。
//
// 约定：速度单位为百分比 -100..100；正值前进，负值后退，0 停止。
package motor

// Driver 是左右两路直流电机的驱动接口。
type Driver interface {
	// SetSpeed 设置左右轮速度（-100..100），负值反转。
	SetSpeed(left, right int16)
	// Stop 滑行停止：方向输入全部为低，PWM=0。
	Stop()
	// Brake 短路刹车：方向输入全部为高，PWM=0。
	Brake()
}
