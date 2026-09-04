import logging

import can
from CAN_Dictionary import *
from byte_packing import *

# Logger config
logging.basicConfig(
    filename="motor_log.log",
    level=logging.INFO,
    format="%(message)s",
    filemode="w"
)

class MotorListener(can.Listener):
    def on_message_received(self, msg: can.message):
        motor_id = msg.arbitration_id

        if not msg.is_rx:
            return

        if len(msg.data) < 2:
            return

        # logging.info(f"Raw: {msg}, Is Error: {msg.is_error_frame}")

        try:
            msg_type = MotorMsgType(msg.data[0])
        except ValueError:
            logging.warning(f"[Motor {motor_id}] Unknown Message Type Code: 0x{msg.data[0]:02X}")
            return
        
        if msg_type == MotorMsgType.MSG_TYPE_ERROR:
            try:
                error_type = MotorErrorType(msg.data[1])
                logging.error(f"{motor_id}: {error_type.name}")
            except ValueError:
                logging.error(f"{motor_id}: Unknown Code 0x{msg.data[1]:02X}")

        elif msg_type == MotorMsgType.MSG_TYPE_TELEMETRY:
            # return
            try:
                telemetry_type = MotorTelemetryType(msg.data[1])
                
                # Verify we have enough bytes to unpack a float
                if len(msg.data) >= 6:
                    value = unpack_to_float(bytearray(msg.data[2:6]))
                    logging.info(f"{motor_id}: {telemetry_type.name} = {value:.4f}")
                else:
                    logging.warning(f"{motor_id}: {telemetry_type.name} (Payload too short)")
                    
            except ValueError:
                logging.warning(f"{motor_id}: Unknown Type 0x{msg.data[1]:02X}")

        elif msg_type in (MotorMsgType.MSG_TYPE_ACK, MotorMsgType.MSG_TYPE_NACK):
            status = "ACK" if msg_type == MotorMsgType.MSG_TYPE_ACK else "NACK"
            try:
                cmd_echo = MotorCmdType(msg.data[1])
                if cmd_echo != MotorCmdType.CMD_HEARTBEAT:                
                    logging.info(f"{motor_id}: {status} {cmd_echo}")
            except ValueError:
                logging.warning(f"{motor_id}: {status} unknown command")