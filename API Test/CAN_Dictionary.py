from enum import Enum, auto

class MotorMsgType(Enum):
    MSG_TYPE_ERROR     = 0X00
    MSG_TYPE_TELEMETRY = 0X01
    MSG_TYPE_ACK       = 0X02
    MSG_TYPE_NACK      = 0X03
    MSG_TYPE_SET       = 0x04

class MotorErrorType(Enum):
    ERROR_GENERAL      = 0X00
    ERROR_UNDERVOLT    = 0X01
    ERROR_OVERVOLT     = 0X02
    ERROR_OVERCURRENT  = 0X03
    ERROR_TEMP         = 0X04
    ERROR_CAN_LOSS     = 0X05
    ERROR_ENCODER_lOSS = 0X06
    ERROR_STUCK        = 0X07

class MotorTelemetryType(Enum):
    TELEMETRY_POSITION = 0X00
    TELEMETRY_VELOCITY = 0X01
    TELEMETRY_TORQUE   = 0X02

class MotorCmdType(Enum):
    CMD_ESTOP     = 0x00
    CMD_START     = 0X01
    CMD_STOP      = 0X02
    CMD_POSITION  = 0X03
    CMD_VELOCITY  = 0X04
    CMD_TORQUE    = 0X05
    CMD_HEARTBEAT = 0x06
    CMD_SET       = 0x07

class MotorState(Enum):
    STATE_IDLE = auto()
    STATE_RUNNING = auto()
    STATE_FAULT = auto()