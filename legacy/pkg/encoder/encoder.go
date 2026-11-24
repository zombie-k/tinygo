package encoder

type Encoder interface {
	Get() int32
	GetTotal() int32
}

type EncoderType uint8

const (
	HARDWARE EncoderType = 0x00
	SOFTWARE EncoderType = 0x01
	OPTICAL  EncoderType = 0x02
)
