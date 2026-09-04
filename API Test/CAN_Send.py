import can
import threading
import time

from byte_packing import *
from CAN_Dictionary import *

# NOTE: Read Logs with Powershell: Get-Content motor_log.log -Wait
# CD "C:\Users\aipexws7\Documents\Alex\Control Software\Computer-side software"

def send_message(bus: can.Bus, array):
    msg = can.Message(
        arbitration_id=0x000,
        data=array,
        is_extended_id=False
    )
    try:
        bus.send(msg)
        # print(msg)
    except can.CanError:
        print("Message NOT sent on CAN Bus")

def send_heartbeat(bus: can.Bus, motor_count):
    pinged_id = 1

    # heartbeat transmissions
    while True:
        bytes = [pinged_id, MotorCmdType.CMD_HEARTBEAT.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        send_message(bus, bytes)
        pinged_id = (pinged_id % motor_count) + 1
        time.sleep(0.05)

def start_CAN_TX(bus: can.Bus, motor_count: int):
    heartbeat_thread = threading.Thread(target=send_heartbeat, args=(bus, motor_count), daemon=True)
    heartbeat_thread.start()
    return heartbeat_thread

def e_stop_all(bus: can.Bus):
    new_message = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    send_message(bus, new_message)

def start_motor(bus:can.Bus, motor_id: int):
    new_message = [motor_id, MotorCmdType.CMD_START.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    send_message(bus, new_message)

def stop_motor(bus: can.Bus, motor_id: int):
    new_message = [motor_id, MotorCmdType.CMD_STOP.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    send_message(bus, new_message)

def set_position(bus: can.Bus, motor_id: int, position: float):
    new_message = [motor_id, MotorCmdType.CMD_POSITION.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    new_message[2:6] = pack_to_bytes(position)
    send_message(bus, new_message)

def set_velocity(bus: can.Bus, motor_id: int, velocity: float):
    new_message = [motor_id, MotorCmdType.CMD_VELOCITY.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    new_message[2:6] = pack_to_bytes(velocity)
    send_message(bus, new_message)

def set_torque(bus: can.Bus, motor_id: int, torque: float):
    new_message = [motor_id, MotorCmdType.CMD_TORQUE.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
    new_message[2:6] = pack_to_bytes(torque)
    send_message(bus, new_message)

def set_min_pos(bus: can.Bus, motor_id: int):
    new_message = [motor_id, MotorCmdType.CMD_SET.value, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
    send_message(bus, new_message)

def set_max_pos(bus: can.Bus, motor_id: int):
    new_message = [motor_id, MotorCmdType.CMD_SET.value, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00]
    send_message(bus, new_message)