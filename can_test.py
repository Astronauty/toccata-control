import can
import time
import keyboard

bus = can.Bus(interface="gs_usb", channel=0, bitrate=100000)

def main():
    while True:
        if keyboard.is_pressed('a'):
            send_message([0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00])
            time.sleep(0.1)
            continue
        if keyboard.is_pressed('d'):
            send_message([0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00])
            time.sleep(0.1)
            continue
        if keyboard.is_pressed('esc'):
            break
        # send_message([0x02,0x02,0x03,0x04,0x05,0x06,0x07,0x08])
        # time.sleep(1)

        message = bus.recv(timeout=0.1)
        if message is not None:
            print(message) 
    

def send_message(array):
    msg = can.Message(
        arbitration_id=0x000,
        data=array,
        is_extended_id=False
    )
    try:
        bus.send(msg)
        print(f"{array} sent on {bus.channel_info}")
    except can.CanError:
        print("Message NOT sent")

if __name__ == "__main__":
    main()
    bus.shutdown()