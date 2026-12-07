package transport

import (
	"errors"
	"fmt"
	"net"
	"strings"
)

// ErrInvalidEndpoint 表示统一连接端点字符串格式非法。
var ErrInvalidEndpoint = errors.New("transport: invalid endpoint")

// EndpointKind 标识统一连接地址的传输介质。
type EndpointKind string

const (
	EndpointSerial EndpointKind = "serial"
	EndpointUDP    EndpointKind = "udp"
)

// Endpoint 表示解析后的连接地址。
type Endpoint struct {
	Kind    EndpointKind
	Address string // serial 为设备路径（/dev/ttyUSB0）；udp 为 host:port（192.168.1.50:9000）
}

// ParseEndpoint 解析统一端点字符串：
//   - "udp://192.168.1.50:9000" -> EndpointUDP, "192.168.1.50:9000"
//   - "serial:///dev/ttyUSB0"   -> EndpointSerial, "/dev/ttyUSB0"
//   - "/dev/ttyUSB0" / "COM3"   -> EndpointSerial, 原样路径
func ParseEndpoint(raw string) (Endpoint, error) {
	s := strings.TrimSpace(raw)
	if s == "" {
		return Endpoint{}, fmt.Errorf("%w: empty endpoint", ErrInvalidEndpoint)
	}
	if strings.HasPrefix(s, "udp://") {
		addr := strings.TrimPrefix(s, "udp://")
		addr = strings.TrimRight(addr, "/")
		if _, _, err := net.SplitHostPort(addr); err != nil {
			return Endpoint{}, fmt.Errorf("%w: %s (%v)", ErrInvalidEndpoint, raw, err)
		}
		return Endpoint{Kind: EndpointUDP, Address: addr}, nil
	}
	if strings.HasPrefix(s, "serial://") {
		dev := strings.TrimPrefix(s, "serial://")
		if dev == "" {
			return Endpoint{}, fmt.Errorf("%w: %s", ErrInvalidEndpoint, raw)
		}
		return Endpoint{Kind: EndpointSerial, Address: dev}, nil
	}
	return Endpoint{Kind: EndpointSerial, Address: s}, nil
}
