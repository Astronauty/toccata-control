import time
import math

import can

import CAN_Recieve
import CAN_Send
from CAN_Dictionary import *
from motor_data import MotorData

NUM_MOTORS = 3

if __name__ == "__main__":
    # init telemetry data
    telemetry_data = MotorData(NUM_MOTORS)

    # CAN bus
    bus = can.Bus(interface="gs_usb", channel=0, bitrate=100000)
    notifier = CAN_Recieve.start_CAN_RX(bus, telemetry_data) # keep as variable to prevent from being GCed
    heartbeat = CAN_Send.start_CAN_TX(bus, NUM_MOTORS) # same idea with the heartbeat

    # # generate sinusoidal functions
    start_time = time.monotonic()
    CAN_Send.start_motor(bus, 1)
    CAN_Send.start_motor(bus, 2)
    CAN_Send.start_motor(bus, 3)
    time.sleep(2)
    CAN_Send.e_stop_all(bus)

    print("Set motor mins:")
    time.sleep(10)
    CAN_Send.set_min_pos(bus, 1)
    CAN_Send.set_min_pos(bus, 2)
    CAN_Send.set_min_pos(bus, 3)
    time.sleep(1)
    print(f"Set motor 1 min to {telemetry_data.get_min_pos(1)}")
    print(f"Set motor 2 min to {telemetry_data.get_min_pos(2)}")
    print(f"Set motor 3 min to {telemetry_data.get_min_pos(3)}")

    print(f"Set motor maxes:")
    time.sleep(10)
    CAN_Send.set_max_pos(bus, 1)
    CAN_Send.set_max_pos(bus, 2)
    CAN_Send.set_max_pos(bus, 3)
    time.sleep(1)
    print(f"Set motor 1 max to {telemetry_data.get_max_pos(1)}")
    print(f"Set motor 2 max to {telemetry_data.get_max_pos(2)}")
    print(f"Set motor 3 max to {telemetry_data.get_max_pos(3)}")

    print("Run Motor to min:")
    CAN_Send.start_motor(bus, 1)
    CAN_Send.start_motor(bus, 2)
    CAN_Send.start_motor(bus, 3)
    time.sleep(2)
    CAN_Send.set_position(bus, 1, -30)
    CAN_Send.set_position(bus, 2, -30)
    CAN_Send.set_position(bus, 3, -30)
    print("Run Motor to max:")
    time.sleep(3)
    CAN_Send.set_position(bus, 1, 30)
    CAN_Send.set_position(bus, 2, 30)
    CAN_Send.set_position(bus, 3, 30)

    print("Sinusoid")
    time.sleep(3)
    middle_1 = (telemetry_data.get_max_pos(1) + telemetry_data.get_min_pos(1))/2
    amplitude_1 = (telemetry_data.get_max_pos(1) - telemetry_data.get_min_pos(1))/2
    middle_2 = (telemetry_data.get_max_pos(2) + telemetry_data.get_min_pos(2))/2
    amplitude_2 = (telemetry_data.get_max_pos(2) - telemetry_data.get_min_pos(2))/2
    middle_3 = (telemetry_data.get_max_pos(3) + telemetry_data.get_min_pos(3))/2
    amplitude_3 = (telemetry_data.get_max_pos(3) - telemetry_data.get_min_pos(3))/2

    while True:
        current_time = time.monotonic() - start_time
        # Sinusoid
        if MotorState.STATE_FAULT in [telemetry_data.get_status(1), telemetry_data.get_status(2), telemetry_data.get_status(3)]:
            CAN_Send.start_motor(bus, 1)
            CAN_Send.start_motor(bus, 2)
            CAN_Send.start_motor(bus, 3)
       
        position_1 = middle_1 + amplitude_1 * math.sin(5*current_time)
        position_2 = middle_2 + amplitude_2 * math.sin(5*current_time)
        position_3 = middle_3 + amplitude_3 * math.sin(5*current_time)
        
        CAN_Send.set_position(bus, 1, position_1)
        CAN_Send.set_position(bus, 2, position_2)
        CAN_Send.set_position(bus, 3, position_3)
        
    
        # if telemetry_data.get_status(2) == MotorState.STATE_FAULT:
        #     CAN_Send.start_motor(bus, 2)
        # CAN_Send.set_position(bus, 2, 20 *math.sin(3 * current_time))

        # if telemetry_data.get_status(3) == MotorState.STATE_FAULT:
        #     CAN_Send.start_motor(bus, 3)
        # CAN_Send.set_position(bus, 3, 20 * math.sin(3 * current_time))

        time.sleep(0.05)