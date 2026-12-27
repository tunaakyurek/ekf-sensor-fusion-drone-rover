#!/usr/bin/env python3
"""Check that the phone stream reaches the Raspberry Pi before a run.

    python check_connection.py --port 5555
"""

import argparse
import time

from rover_fusion.phone_stream import listen


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--protocol", choices=["udp", "tcp"], default="udp")
    parser.add_argument("--duration", type=float, default=10.0, help="seconds to listen")
    args = parser.parse_args()

    deadline = time.monotonic() + args.duration
    count, last = 0, None
    print(f"Waiting for samples on {args.protocol.upper()} port {args.port} for {args.duration:.0f} s ...")
    for last in listen(args.port, args.protocol, stop=lambda: time.monotonic() > deadline):
        count += 1
    if last is None:
        raise SystemExit("No samples received. Check the address, the port, the firewall and that both "
                         "devices are on the same network.")
    print(f"{count} samples, {count / args.duration:.1f} Hz on average")
    print(f"accelerometer {last.accel}\ngyroscope     {last.gyro}\nmagnetometer  {last.mag}")
    print(f"GNSS          {last.latitude}, {last.longitude} (accuracy {last.gps_accuracy} m)")


if __name__ == "__main__":
    main()
