package vehicle

import (
	"testing"
	"time"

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

func TestTelemetryFaultIgnoresStaleBeforeGrace(t *testing.T) {
	stale := protocol.Telemetry{Mode: 0, Flags: 0x02}
	if err := telemetryFault(stale, time.Now().Add(time.Second)); err != nil {
		t.Fatal(err)
	}
	if err := telemetryFault(stale, time.Now().Add(-time.Millisecond)); err == nil {
		t.Fatal("stale telemetry after grace should drop the link")
	}
	armed := protocol.Telemetry{Mode: 3, Flags: 0x01}
	if err := telemetryFault(armed, time.Now().Add(-time.Second)); err != nil {
		t.Fatal(err)
	}
}
