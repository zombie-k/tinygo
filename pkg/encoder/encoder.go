package encoder

type Encoder interface {
	Get() int32
	GetTotal() int32
}

type EncoderType uint8

const (
	Hardware EncoderType = 0x00
	Software EncoderType = 0x01
	Optical  EncoderType = 0x02
)
