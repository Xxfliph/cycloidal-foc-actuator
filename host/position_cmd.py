import struct
import threading
import time
import can

CHANNEL = "COM9"
CMD_ID = 0x201
HB_ID = 0x701
VEL_SCALE = 0.01
ANGLE_SCALE = 0.01
SEND_PERIOD = 0.05
MAX_SPEED = 15.0  # motor rad/s

def make_position_command(angle, speed):
    return struct.pack("<Bhh3x", 2, round(angle / ANGLE_SCALE), round(speed / VEL_SCALE))

def make_stop_command():
    return struct.pack("<B7x", 0)

# runs in the background: sends the current command every 50 ms, keeps the newest heartbeat
def bus_loop(bus, shared, stop_flag):
    next_send = time.monotonic()
    while not stop_flag.is_set():
        if time.monotonic() >= next_send:
            bus.send(can.Message(arbitration_id=CMD_ID, data=shared["command"], is_extended_id=False))
            next_send += SEND_PERIOD
        msg = bus.recv(timeout=0.01)
        if msg is not None and msg.arbitration_id == HB_ID:
            shared["latest"] = struct.unpack("<BBhhh", msg.data)

def main():
    bus = can.Bus(interface="slcan", channel=CHANNEL, bitrate=1000000)
    shared = {"command": make_stop_command(), "latest": None}
    stop_flag = threading.Event()
    thread = threading.Thread(target=bus_loop, args=(bus, shared, stop_flag))
    thread.start()

    try:
        while True:
            text = input("angle> ")
            if text == "q":
                break
            if text == "":
                print(shared["latest"])  # (counter, state, vel, vel target, iq mA), velocities x100
            else:
                shared["command"] = make_position_command(float(text), MAX_SPEED)
    finally:
        stop_flag.set()
        thread.join()
        bus.send(can.Message(arbitration_id=CMD_ID, data=make_stop_command(), is_extended_id=False))
        bus.shutdown()

if __name__ == "__main__":
    main()