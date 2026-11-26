package follow

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/protocol"
)

func TestLinkBroken(t *testing.T) {
	ok := protocol.Telemetry{Mode: 3, Flags: 0x01}
	if LinkBroken(ok) {
		t.Fatal("armed link")
	}
	if !LinkBroken(protocol.Telemetry{Mode: 0, Flags: 0x01}) {
		t.Fatal("manual")
	}
	if !LinkBroken(protocol.Telemetry{Mode: 3, Flags: 0x00}) {
		t.Fatal("disarmed")
	}
	if !LinkBroken(protocol.Telemetry{Mode: 3, Flags: 0x01 | 0x80}) {
		t.Fatal("failsafe")
	}
}
