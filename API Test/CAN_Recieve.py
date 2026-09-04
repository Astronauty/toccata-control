import logging

import can
from CAN_Dictionary import *
from byte_packing import *
from motor_data import MotorData

# NOTE: Read Logs with Powershell: Get-Content motor_log.log -Wait
# CD "C:\Users\aipexws7\Documents\Alex\Control Software\Computer-side software"

# Logger config
logging.basicConfig(
    filename="motor_log.log",
    level=logging.INFO,
    format="%(message)s",
    filemode="w"
)

def start_CAN_RX(bus: can.Bus, motor_data: MotorData):
    motor_listener = MotorListener(motor_data)
    notifier = can.Notifier(bus, [motor_listener])
    return notifier

class MotorListener(can.Listener):
    def __init__(self, motor_data: MotorData):
        super().__init__()
        self.motor_data = motor_data

    def on_message_received(self, msg: can.message):
        motor_id = msg.arbitration_id

        # print(f"Raw: {msg}, Is Error: {msg.is_error_frame}")

        if not msg.is_rx:
            return
        if len(msg.data) < 2:
            return

        try:
            msg_type = MotorMsgType(msg.data[0])
        except ValueError:
            logging.warning(f"[Motor {motor_id}] Unknown Message Type Code: 0x{msg.data[0]:02X}")
            return
        
        match msg_type:
            case MotorMsgType.MSG_TYPE_ERROR: 
                try:
                    error_type = MotorErrorType(msg.data[1])
                    self.motor_data.data[motor_id].last_error = error_type
                    self.motor_data.data[motor_id].motor_status = MotorState.STATE_FAULT
                    logging.error(f"{motor_id}: {error_type.name}")
                except ValueError:
                    logging.error(f"{motor_id}: Unknown Code 0x{msg.data[1]:02X}")
            case MotorMsgType.MSG_TYPE_TELEMETRY:
                try:
                    telemetry_type = MotorTelemetryType(msg.data[1])
                
                    # Verify we have enough bytes to unpack a float
                    if len(msg.data) >= 6:
                        value = unpack_to_float(bytearray(msg.data[2:6]))

                        match telemetry_type:
                            case MotorTelemetryType.TELEMETRY_POSITION:
                                self.motor_data.data[motor_id].current_position = value
                            case MotorTelemetryType.TELEMETRY_VELOCITY:
                                self.motor_data.data[motor_id].current_velocity = value
                            case MotorTelemetryType.TELEMETRY_TORQUE:
                                self.motor_data.data[motor_id].current_torque = value
                        # logging.info(f"{motor_id}: {telemetry_type.name} = {value:.4f}")
                    else:
                        pass
                        logging.warning(f"{motor_id}: {telemetry_type.name} (Payload too short)")    
                except ValueError:
                    pass
                    logging.warning(f"{motor_id}: Unknown Type 0x{msg.data[1]:02X}")
            case MotorMsgType.MSG_TYPE_ACK | MotorMsgType.MSG_TYPE_NACK:
                status = "ACK" if msg_type == MotorMsgType.MSG_TYPE_ACK else "NACK"
                try:
                    cmd_echo = MotorCmdType(msg.data[1])
                    match cmd_echo:
                        case MotorCmdType.CMD_ESTOP | MotorCmdType.CMD_STOP:
                            self.motor_data.data[motor_id].motor_status = MotorState.STATE_IDLE
                        case MotorCmdType.CMD_HEARTBEAT:
                            pass
                        case __:
                            self.motor_data.data[motor_id].motor_status = MotorState.STATE_RUNNING

                    logging.info(f"{motor_id}: {status} {cmd_echo}")
                except ValueError:
                    logging.warning(f"{motor_id}: {status} unknown command")
            case MotorMsgType.MSG_TYPE_SET:
                if (msg.data[1] == 0x01):
                    min_pos = unpack_to_float(msg.data[2:6])
                    self.motor_data.data[motor_id].min_pos = min_pos
                    logging.info(f"{motor_id}: Set min_pos at {min_pos}")
                elif(msg.data[1] == 0x02):
                    max_pos = unpack_to_float(msg.data[2:6])
                    self.motor_data.data[motor_id].max_pos = max_pos
                    logging.info(f"{motor_id}: Set max_pos at {max_pos}")
                else:
                    logging.warning(f"{motor_id}: Unknown hardstop {msg.data[1]}")
