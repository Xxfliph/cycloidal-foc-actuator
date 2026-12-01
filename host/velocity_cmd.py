import struct
import time
import can

# 1. constants
CHANNEL = "COM8"
CMD_ID = 0x201
HB_ID = 0x701
VEL_SCALE = 0.01
SEND_PERIOD = 0.05
STATE_NAMES = {0: "stopped", 1: "running", 2: "timeout"}

# 2. make_command(mode, vel)
def make_command(mode, vel):
    return struct.pack("<Bh5x", mode, round(vel / VEL_SCALE))

# 3. decode_heartbeat(data)
def decode_heartbeat(data):
    counter, state, vel_counts, target_counts, iq = struct.unpack("<BBhhh", data)
    return counter, state, vel_counts * VEL_SCALE, target_counts * VEL_SCALE, iq

# 4. SEQUENCE list
SEQUENCE = [(2, 1, 0.0), (5, 1, 10.0), (5, 1, -5.0), (3, 1, 0.0), (2, 0, 0.0)]
def main():
    bus = can.Bus(interface="slcan", channel=CHANNEL, bitrate=1000000)
    last_counter = None

    try:
        for seconds, mode, vel in SEQUENCE:
            print(f"--- mode {mode}, target {vel:.2f} rad/s for {seconds} s ---")
            step_end = time.monotonic() + seconds
            next_send = time.monotonic()

            while time.monotonic() < step_end:
                # send the command every SEND_PERIOD (50 ms)
                if time.monotonic() >= next_send:
                    cmd = can.Message(arbitration_id=CMD_ID, data=make_command(mode, vel), is_extended_id=False)
                    bus.send(cmd)
                    next_send += SEND_PERIOD

                # wait up to 10 ms for a frame; None if nothing came
                msg = bus.recv(timeout=0.01)
                if msg is not None and msg.arbitration_id == HB_ID:
                    counter, state, hb_vel, hb_target, iq = decode_heartbeat(msg.data)

                    # counter should go up by 1 (255 -> 0 counts as +1)
                    if last_counter is not None:
                        expected = (last_counter + 1) % 256
                        if counter != expected:
                            lost = (counter - expected) % 256
                            print(f"lost {lost} heartbeat(s)")
                    last_counter = counter

                    print(f"#{counter:4d} {STATE_NAMES[state]:8s} vel {hb_vel:6.2f}  target {hb_target:6.2f}  iq {iq:4d} mA")
    finally:
        # runs on normal end, an error, or Ctrl+C: stop the motor, free the COM port
        stop = can.Message(arbitration_id=CMD_ID, data=make_command(0, 0.0), is_extended_id=False)
        bus.send(stop)
        bus.shutdown()


if __name__ == "__main__":
    main()