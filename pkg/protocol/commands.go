package protocol

// Device types carried in the DEV field.
const (
	DevSystem   uint8 = 0x00
	DevChassis  uint8 = 0x01
	DevSteering uint8 = 0x02
	DevSonar    uint8 = 0x03
	DevTracker  uint8 = 0x04
	DevIMU      uint8 = 0x05
)

// System commands.
const (
	CmdSystemStop         uint8 = 0x00
	CmdSystemPing         uint8 = 0x01
	CmdSystemStatus       uint8 = 0x02
	CmdSystemSetMode      uint8 = 0x10
	CmdSystemSetReady     uint8 = 0x11
	CmdSystemSetTelemetry uint8 = 0x12
	CmdSystemReset        uint8 = 0xFF
)

// Chassis commands.
const (
	CmdChassisStop     uint8 = 0x00
	CmdChassisDrive    uint8 = 0x01
	CmdChassisWheel    uint8 = 0x02
	CmdChassisSetPID   uint8 = 0x03
	CmdChassisSetLevel uint8 = 0x04
)

// Steering commands.
const (
	CmdSteeringAngle  uint8 = 0x01
	CmdSteeringPulse  uint8 = 0x02
	CmdSteeringCenter uint8 = 0x03
)

// Sonar commands.
const (
	CmdSonarRead     uint8 = 0x01
	CmdSonarSetServo uint8 = 0x02
)

// Tracker commands.
const (
	CmdTrackerRead uint8 = 0x01
)

// IMU commands.
const (
	CmdIMUReadYaw  uint8 = 0x01
	CmdIMUResetYaw uint8 = 0x02
)

// Unsolicited event commands (sent as TypeEvt from the car).
const (
	CmdEvtTelemetry   uint8 = 0x20
	CmdEvtObstacle    uint8 = 0x21
	CmdEvtModeChanged uint8 = 0x22
	CmdEvtError       uint8 = 0x23
)

// Result codes are the first payload byte of a response frame.
const (
	ResultOK          uint8 = 0
	ResultBadFrame    uint8 = 1
	ResultUnknownCmd  uint8 = 2
	ResultBadParam    uint8 = 3
	ResultBusy        uint8 = 4
	ResultNotArmed    uint8 = 5
	ResultUnsupported uint8 = 6
)
