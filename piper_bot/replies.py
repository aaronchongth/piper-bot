"""Whether the motors answer a write: 0 (no) for ICON, 1 (yes, as they come) for LeRobot and the other scripts here.

    python -m piper_bot.replies            only show it
    python -m piper_bot.replies 0          the five arm motors, for tools/deploy.sh real-arm
    python -m piper_bot.replies 1          back, before using LeRobot or piper_bot

It is stored in the motors. Refused while a motor has torque. Stop ICON first: only one program can use the port.
"""
import argparse
import time

import scservo_sdk

from .config import PORT

LEVEL, TORQUE, LOCK = 8, 40, 55     # Response_Status_Level, Torque_Enable, Lock (0 lets the stored settings change)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("level", nargs="?", type=int, choices=(0, 1))
    parser.add_argument("--ids", type=int, nargs="+", default=[1, 2, 3, 4, 5], help="6 is the grinder's motor")
    args = parser.parse_args()
    port, packets = scservo_sdk.PortHandler(PORT), scservo_sdk.PacketHandler(0)
    if not port.openPort() or not port.setBaudRate(1_000_000):
        raise SystemExit(f"Could not open {PORT}")

    def read(motor, address):
        for _ in range(20):     # a motor that is storing a setting does not answer for a moment
            value, failed, _ = packets.read1ByteTxRx(port, motor, address)
            if not failed:
                return value
            time.sleep(0.02)
            port.ser.reset_input_buffer()
        raise SystemExit(f"Motor {motor} does not answer. Motors before it may already be changed: run this again.")

    def write(motor, address, value):       # without waiting for the answer, which may or may not come
        packets.write1ByteTxOnly(port, motor, address, value)
        time.sleep(0.02)
        port.ser.reset_input_buffer()       # or the next read takes the answer for its own

    try:
        for motor in args.ids:
            if read(motor, TORQUE):
                raise SystemExit(f"Motor {motor} has torque on. Nothing was changed.")
        for motor in args.ids:
            was = read(motor, LEVEL)
            if args.level is not None and was != args.level:
                write(motor, LOCK, 0)
                write(motor, LEVEL, args.level)
                write(motor, LOCK, 1)
            now, lock = read(motor, LEVEL), read(motor, LOCK)
            print(f"motor {motor}: {was} -> {now}" if was != now else f"motor {motor}: {now}", "" if lock else "(LEFT UNLOCKED)")
            if args.level is not None and (now != args.level or not lock):
                raise SystemExit("That did not work.")
    finally:
        port.closePort()


if __name__ == "__main__":
    main()
