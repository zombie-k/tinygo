package tracking

import (
	"github.com/zombie-k/tinygo/pkg/tool"
	"machine"
)

type Tracker struct {
	pins      [5]machine.Pin
	lastError int32
}

func NewTracker(pins ...machine.Pin) *Tracker {
	t := &Tracker{}
	for i := range pins {
		pins[i].Configure(machine.PinConfig{Mode: machine.PinInputPullup})
		t.pins[i] = pins[i]
	}
	return t
}

func (t *Tracker) GetErrors() int32 {
	sum := int32(0)
	activeCount := int32(0)
	//print("tracker [")
	for i := range t.pins {
		s := t.pins[i].Get()
		if !s {
			sum = sum + int32(200-i*100)
			activeCount++
		}
		//print(" " + strconv.FormatBool(s))
	}
	//println(" ]")

	if activeCount == 0 {
		//	if t.lastError < 0 {
		//		return 300
		//	}
		//	if t.lastError > 0 {
		//		return -300
		//	}
		return 0
	}

	errorVal := sum / activeCount
	t.lastError = errorVal
	return errorVal
}

// GetMask 返回 5 路循迹的位掩码，bit0..bit4 对应引脚 0..4。
// 低电平表示压线/触发，置 1。
func (t *Tracker) GetMask() uint16 {
	var mask uint16
	for i := range t.pins {
		if !t.pins[i].Get() {
			mask |= 1 << uint(i)
		}
	}
	return mask
}

func (t *Tracker) GetPinState() string {
	state := ""
	for i := range t.pins {
		s := t.pins[i].Get()
		if s {
			state += " " + tool.Itoa(1)
		} else {
			state += " " + tool.Itoa(0)
		}
	}
	return state
}
