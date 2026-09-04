import can
import usb.core

from byte_packing import *
from CAN_Dictionary import *
from motor_listener import MotorListener

# NOTE: Read Logs with Powershell: Get-Content motor_log.log -Wait
# CD "C:\Users\aipexws7\Documents\Alex\Control Software\Computer-side software"

def send_message(array):
    msg = can.Message(
        arbitration_id=0x000,
        data=array,
        is_extended_id=False
    )
    try:
        bus.send(msg)
        print(msg)
    except can.CanError:
        print("Message NOT sent on CAN Bus")

current_message = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

if __name__ == "__main__":
    bus = can.Bus(interface="gs_usb", channel=0, bitrate=100000)

    # Listener
    motor_listener = MotorListener()
    notifier = can.Notifier(bus, [motor_listener])

    # heartbeat transmissions
    msg = can.Message(
        arbitration_id=0x000,
        data= bytearray([0x99, MotorCmdType.CMD_HEARTBEAT.value, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]),
        is_extended_id=False
    )
    heartbeat = bus.send_periodic(msg, 0.05)

    # Sending commands
    while True:
        user_input = input("CMD:").strip().split(" ")
        new_message = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        
        if user_input[0] == "STOP":
            send_message(new_message)
            continue

        if len(user_input) < 2:
            continue

        cmd_string = user_input[1]

        try:
            match cmd_string:
                case "START":
                    new_message[1] = MotorCmdType.CMD_START.value
                case "STOP":
                    new_message[1] = MotorCmdType.CMD_STOP.value
                case "P":
                    new_message[1] = MotorCmdType.CMD_POSITION.value
                    new_message[2:6] = pack_to_bytes(float(user_input[2]))
                # case "V":
                #     new_message[1] = MotorCmdType.CMD_VELOCITY.value
                #     new_message[2:6] = pack_to_bytes(float(user_input[2]))
                # case "T":
                #     new_message[1] = MotorCmdType.CMD_TORQUE.value
                #     new_message[2:6] = pack_to_bytes(float(user_input[2]))
                case "ESC":
                    break
                # case _:
                #     print("Invalid command")
            new_message[0] = int(user_input[0])
            send_message(new_message)
        except IndexError:
            print("Not enough arguments")
        except ValueError:
            print("invalid ID or argument")
    heartbeat.shutdown()
    motor_listener.shutdown()
    bus.shutdown()


