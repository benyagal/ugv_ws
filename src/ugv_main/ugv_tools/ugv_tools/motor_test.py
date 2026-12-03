#!/usr/bin/env python3
"""Drive each wheel motor ALONE at a raw PWM duty and log all 4 encoders and
the battery voltage, to check every motor/driver channel individually.

  1. Robot lifted (all wheels free): every motor should reach a similar speed
     and only the driven wheel's encoder should move.
  2. Robot on the ground, driven wheel held/blocked: the voltage sag shows
     whether the stalled motor actually draws current (no sag = no power).

ugv_bringup / ugv_driver MUST be stopped: only one process may use the
board's serial port. Motor order (app_fourwheel.c): m1=front-left,
m2=rear-left, m3=front-right, m4=rear-right.

Run with: ros2 run ugv_tools motor_test [--duty 100] [--duration 3] [--motors FL,RR] [--auto]
"""
import argparse
import os
import sys
import time

try:
    from Rosmaster_Lib import Rosmaster
except ImportError:
    print("Rosmaster_Lib not importable - install it first (see Rosmaster_install.txt)")
    sys.exit(1)

SERIAL_PORT = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
CAR_TYPE = 4
MOTORS = ['FL', 'RL', 'FR', 'RR']
# Same scale as ugv_bringup.METERS_PER_PULSE.
METERS_PER_PULSE = 0.204203 / 1320.0 * 0.82
SAMPLE_PERIOD = 0.05
IDLE_TIME = 1.0


def port_users(port):
    target = os.path.realpath(port)
    users = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            fd_dir = f'/proc/{pid}/fd'
            if any(os.path.realpath(os.path.join(fd_dir, fd)) == target for fd in os.listdir(fd_dir)):
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    cmdline = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
                users.append(f"{pid}: {cmdline}")
        except OSError:
            continue
    return users


def connect():
    bot = Rosmaster(car_type=CAR_TYPE, com=SERIAL_PORT, debug=False)
    bot.create_receive_threading()
    bot.set_auto_report_state(True, forever=False)
    time.sleep(0.5)
    print(f"Connected on {SERIAL_PORT}, MCU firmware version: {bot.get_version()}")
    return bot


def sample(bot, duration):
    """Return [(t, encoders[4], voltage)] sampled for duration seconds."""
    samples = []
    start = time.monotonic()
    while (t := time.monotonic() - start) < duration:
        samples.append((t, list(bot.get_motor_encoder()), bot.get_battery_voltage()))
        time.sleep(SAMPLE_PERIOD)
    return samples


def wheel_speeds(samples):
    """Signed speed [m/s] of each wheel over the last 2/3 of the run (skips spin-up)."""
    tail = samples[len(samples) // 3:]
    (t0, e0, _), (t1, e1, _) = tail[0], tail[-1]
    return [(b - a) * METERS_PER_PULSE / (t1 - t0) for a, b in zip(e0, e1)]


def run_motor(bot, index, duty, duration):
    duties = [0, 0, 0, 0]
    duties[index] = -duty  # negative duty = forward (see ugv_driver)
    idle = [v for _, _, v in sample(bot, IDLE_TIME)]
    idle_v = sum(idle) / len(idle)
    bot.set_motor(*duties)
    try:
        samples = sample(bot, duration)
    finally:
        bot.set_motor(0, 0, 0, 0)

    volts = [v for _, _, v in samples[len(samples) // 3:]]
    speeds = wheel_speeds(samples)
    for t, enc, v in samples[::4]:
        print(f"  t={t:4.1f}s  enc={enc}  V={v:5.2f}")
    print("  speed [m/s]: " + "  ".join(f"{n}={s:+.3f}" for n, s in zip(MOTORS, speeds)))
    print(f"  voltage: idle {idle_v:.2f} V, loaded avg {sum(volts) / len(volts):.2f} V, min {min(volts):.2f} V")
    return speeds, idle_v, sum(volts) / len(volts), min(volts)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duty', type=float, default=100.0, help='raw PWM duty [-100,100], positive = forward')
    parser.add_argument('--duration', type=float, default=3.0, help='seconds per motor')
    parser.add_argument('--motors', default=','.join(MOTORS), help='comma-separated subset of FL,RL,FR,RR')
    parser.add_argument('--auto', action='store_true', help='do not wait for Enter before each motor')
    args = parser.parse_args()

    if not -100.0 <= args.duty <= 100.0:
        parser.error('--duty must be in [-100, 100]')
    selected = [m.strip().upper() for m in args.motors.split(',')]
    if not selected or any(m not in MOTORS for m in selected):
        parser.error(f'--motors must be a subset of {",".join(MOTORS)}')

    users = port_users(SERIAL_PORT)
    if users:
        print("Serial port is in use - stop ugv_bringup/ugv_driver first:\n  " + "\n  ".join(users))
        sys.exit(1)

    bot = connect()
    results = {}
    try:
        for name in selected:
            if not args.auto:
                input(f"\n{name}: duty {args.duty:+.0f} for {args.duration:.1f}s - press Enter to start...")
            else:
                print(f"\n{name}: duty {args.duty:+.0f} for {args.duration:.1f}s")
            results[name] = run_motor(bot, MOTORS.index(name), args.duty, args.duration)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        bot.set_motor(0, 0, 0, 0)

    if results:
        print("\nmotor  driven[m/s]  other wheels [m/s]           idle V  avg V  min V  sag V")
        for name, (speeds, idle_v, avg_v, min_v) in results.items():
            others = "  ".join(f"{n}={s:+.2f}" for n, s in zip(MOTORS, speeds) if n != name)
            print(f"{name:5}  {speeds[MOTORS.index(name)]:+11.3f}  {others}  {idle_v:6.2f}  {avg_v:5.2f}"
                  f"  {min_v:5.2f}  {idle_v - avg_v:5.2f}")


if __name__ == '__main__':
    main()
