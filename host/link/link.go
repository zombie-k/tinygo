// Package link 封装上位机与 STM32 小车之间的串口链路。
//
// 串口固定按 8N1（8 数据位、无校验、1 停止位）打开，并设置 50ms 读超时，
// 使 ReadOne/ReadResponse 能在各自 deadline 到期后返回而不会永久阻塞。
// 协议解析器在 Client 生命周期内持续复用，因此跨多次 Read 到达的半帧
// 能够正确拼接；一次 Read 可能包含多个完整帧，解析出的帧全部进入
// pending 队列，避免一次读取多帧时丢帧。
package link

import (
	"errors"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

// ErrTimeout 表示在给定时间内没有收到数据包。
// ReadResponse 在超时前未等到 seq 匹配的响应时同样返回该错误。
var ErrTimeout = errors.New("timeout")

// Client 表示一条已打开的串口链路。
//
// port 是底层串口；parser 在多次读取之间保持状态，保证分片到达的帧也能解析；
// pending 缓存已解析但尚未取走的数据包——一次串口读取可能包含多帧（例如
// 响应前后夹着遥测事件），先入队再由 ReadOne 依次取出，避免丢帧。
type Client struct {
	port    serial.Port
	parser  *protocol.Parser
	pending []protocol.Packet
}

// Open 按 8N1（8 数据位、无校验、1 停止位）打开串口，并设置 50ms 读超时。
//
// 50ms 读超时是 ReadOne/ReadResponse 能在各自 deadline 内返回的前提：
// 底层 Read 最多阻塞 50ms，上层便可周期性检查剩余时间。
// 设置超时失败时会关闭已打开的端口，避免句柄泄漏。
func Open(portName string, baud int) (*Client, error) {
	port, err := serial.Open(portName, &serial.Mode{
		BaudRate: baud,
		DataBits: 8,
		Parity:   serial.NoParity,
		StopBits: serial.OneStopBit,
	})
	if err != nil {
		return nil, err
	}
	if err := port.SetReadTimeout(50 * time.Millisecond); err != nil {
		port.Close()
		return nil, err
	}
	return &Client{port: port, parser: protocol.NewParser()}, nil
}

// Close 关闭串口并释放底层资源。
func (c *Client) Close() error {
	return c.port.Close()
}

// Send 编码并发送一个数据包。
//
// 编码在栈上定长缓冲区完成；负载超过协议上限时 Encode 返回 0，视为失败。
// 串口 Write 不保证一次写完全部字节，因此检查 n != size 并返回
// "short write"，防止对端收到被截断的帧后解析错位。
func (c *Client) Send(p protocol.Packet) error {
	var buf [protocol.MaxFrameLen]byte
	size := p.Encode(buf[:])
	if size == 0 {
		return errors.New("protocol encode failed")
	}
	n, err := c.port.Write(buf[:size])
	if err != nil {
		return err
	}
	if n != size {
		return errors.New("short write")
	}
	return nil
}

// feed 逐字节解析数据，把所有完整数据包追加到待取队列。
// parser 状态跨调用保留，因此一个帧被拆到多次 feed 也能正确还原；
// 一次 feed 内解析出的多个帧都会入队，不会只保留最后一个。
func (c *Client) feed(data []byte) {
	for _, b := range data {
		if p, ok := c.parser.Feed(b); ok {
			c.pending = append(c.pending, p)
		}
	}
}

// popPending 取走队列中的第一个数据包（调用方需保证队列非空）。
func (c *Client) popPending() protocol.Packet {
	p := c.pending[0]
	c.pending = c.pending[1:]
	return p
}

// ReadOne 读取并返回任意一个完整数据包。
//
// 若待取队列非空则直接返回，不访问串口；否则在 timeout 内循环读取：
// 每次 Read 受端口 50ms 超时限制，读到的字节交给 parser 累积解析。
// 一个完整帧可能由多次 Read 拼成，未完成时 parser 会保留中间状态。
// 到期仍无完整帧返回 ErrTimeout；串口读错误原样返回。
func (c *Client) ReadOne(timeout time.Duration) (protocol.Packet, error) {
	if len(c.pending) > 0 {
		return c.popPending(), nil
	}
	deadline := time.Now().Add(timeout)
	buf := make([]byte, 64)
	for time.Now().Before(deadline) {
		n, err := c.port.Read(buf)
		if err != nil {
			return protocol.Packet{}, err
		}
		c.feed(buf[:n])
		if len(c.pending) > 0 {
			return c.popPending(), nil
		}
	}
	return protocol.Packet{}, ErrTimeout
}

// ReadResponse 读取直到收到匹配 seq 的响应帧。
//
// 其它帧（如 EVT 遥测）或 seq 不匹配的响应会被丢弃并继续读取，
// 总等待时间受 timeout 约束；超时仍未匹配到则返回 ErrTimeout。
func (c *Client) ReadResponse(seq uint8, timeout time.Duration) (protocol.Packet, error) {
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		p, err := c.ReadOne(time.Until(deadline))
		if err != nil {
			return protocol.Packet{}, err
		}
		if p.Type == protocol.TypeRsp && p.Seq == seq {
			return p, nil
		}
	}
	return protocol.Packet{}, ErrTimeout
}
