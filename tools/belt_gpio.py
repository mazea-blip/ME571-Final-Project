# /// script
# requires-python = ">=3.10"
# dependencies = ["lgpio>=0.2.2"]
# ///
"""Drives the belt's motors on the Raspberry Pi from tools/live.py's zones.

On the Pi:
    uv run tools/belt_gpio.py           # wait for live.py on 127.0.0.1:8090
    uv run tools/belt_gpio.py --test    # ramp each zone's motor from weak to full, in order

live.py runs on the laptop and reaches this through an SSH tunnel (docs/raspberry-pi.md). After
each depth frame it sends a strength from 0 to 100 per zone: 0 while the zone is clear, and
its Strength slider's level while the zone is red. Each zone's pin drives its motor with PWM,
switching it --freq times a second and on for a share of each cycle (the duty cycle) that goes
from --min-duty at strength 1 to --max-duty at 100. Each pin's PWM runs from start to finish and
only its duty changes, 0% while the motor is off: stopping lgpio's PWM and starting it again, over
and over, made every pin's PWM go dead after a minute or two of use (Motors.set).

    Zone        GPIO  Header pin
    Far-Left    26    37
    Left        19    35
    Near-Left   13    33
    Near-Right  17    11
    Right       27    13
    Far-Right   22    15

Every pin goes low when no line has come for --watchdog seconds (live.py stalled or the link
dropped), when live.py disconnects, and when this program stops.
"""

import argparse
import glob
import os
import signal
import socket
import sys
import time
from datetime import datetime

os.environ.setdefault("LG_WD", "/tmp")  # lgpio leaves a notification pipe in this directory
import lgpio  # noqa: E402

ZONES = ["Far-Left", "Left", "Near-Left", "Near-Right", "Right", "Far-Right"]  # tools/live.py's order
PINS = [26, 19, 13, 17, 27, 22]  # BCM GPIO numbers, one per zone
PROTOCOL = "2"  # 1 was on/off; 2 sends a strength per zone. Must match tools/live.py.


def log(msg: str) -> None:
    print(f"{datetime.now().strftime('%H:%M:%S.%f')[:-3]} {msg}", flush=True)


def find_chip(pin: int) -> int:
    """The gpiochip with the 40-pin header: 4 on this Pi 5's kernel, 0 on others."""
    for path in sorted(glob.glob("/dev/gpiochip*")):
        try:
            handle = lgpio.gpiochip_open(int(path.removeprefix("/dev/gpiochip")))
        except (lgpio.error, ValueError):  # root-only chip
            continue
        try:
            name = lgpio.gpio_get_line_info(handle, pin)[3]
        except lgpio.error:  # chip has fewer lines
            name = None
        finally:
            lgpio.gpiochip_close(handle)
        if name == f"GPIO{pin}":
            return int(path.removeprefix("/dev/gpiochip"))
    raise SystemExit(f"No gpiochip has GPIO{pin}, or none of them are readable by this user.")


class Motors:
    def __init__(self, chip: int, pins: list[int], freq: float, min_duty: float, max_duty: float):
        self.handle = lgpio.gpiochip_open(chip)
        self.pins, self.freq, self.min_duty, self.max_duty = pins, freq, min_duty, max_duty
        for pin in pins:
            lgpio.gpio_claim_output(self.handle, pin, 0)
            lgpio.tx_pwm(self.handle, pin, freq, 0)  # runs until close(), at 0% while the motor is off
        self.off = (0,) * len(pins)
        self.levels = self.off

    def duty(self, level: int) -> float:
        """Strength 0-100 to duty cycle in percent: 0 is off, 1 is --min-duty, 100 is --max-duty."""
        if level <= 0:
            return 0.0
        return self.min_duty + (self.max_duty - self.min_duty) * (level - 1) / 99

    def set(self, levels: tuple[int, ...]) -> None:
        """Set each pin's PWM duty for these strengths, 0% for off. The PWM is never stopped here: on
        2026-12-02, stopping it (tx_pwm with frequency 0) whenever a motor stopped and starting it
        again for the next made every pin's PWM go dead, for good, after 70-150 s and 1,200-1,600
        stops and starts on unused pins, while every call kept succeeding; only a new process
        recovered. A start straight after a stop was also lost outright. Changing a running PWM's
        duty instead held up for 4 minutes and 3,400 changes on six pins."""
        done = list(self.levels)
        for i, (pin, old, new) in enumerate(zip(self.pins, self.levels, levels)):
            if new == old:
                continue
            try:
                lgpio.tx_pwm(self.handle, pin, self.freq, self.duty(new))
            except lgpio.error as e:  # e.g. this pin's queue of PWM changes is full: try again next tick
                log(f"{ZONES[i]}: PWM change to {new} failed ({e}), retrying")
                continue
            done[i] = new
        self.levels = tuple(done)

    def describe(self, levels: tuple[int, ...]) -> str:
        return ", ".join(f"{zone} {level} (duty {self.duty(level):.0f}%)"
                         for zone, level in zip(ZONES, levels) if level) or "none"

    def close(self) -> None:
        """Every pin to 0%, then stop the PWM and hold the pins low."""
        self.set(self.off)
        time.sleep(0.01)  # a change takes effect at the end of the PWM cycle in progress
        for pin in self.pins:
            try:
                lgpio.tx_pwm(self.handle, pin, 0, 0)
            except lgpio.error:
                pass
        time.sleep(0.01)
        for pin in self.pins:
            lgpio.gpio_write(self.handle, pin, 0)
        lgpio.gpiochip_close(self.handle)


def parse(line: bytes, n: int) -> tuple[int, ...] | None:
    """A line of n strengths 0-100, e.g. b"0 0 45 0 0 100"; None if it isn't one."""
    parts = line.split()
    if len(parts) != n or not all(p.isdigit() for p in parts):
        return None
    levels = tuple(int(p) for p in parts)
    return levels if max(levels) <= 100 else None


def serve(motors: Motors, host: str, port: int, watchdog: float) -> None:
    n = len(motors.pins)
    with socket.create_server((host, port)) as server:
        log(f"waiting for live.py on {host}:{port}")
        while True:
            conn, _ = server.accept()
            log("live.py connected")
            reason = "live.py disconnected"
            with conn:
                conn.settimeout(watchdog)
                try:
                    conn.sendall(f"belt-gpio {PROTOCOL} {n}\n".encode())
                    buf = b""
                    while data := conn.recv(256):
                        *lines, buf = (buf + data).split(b"\n")
                        buf = buf[-256:]
                        for line in reversed(lines):  # only the newest complete line matters
                            levels = parse(line, n)
                            if levels is not None:
                                was_on = [bool(x) for x in motors.levels]
                                motors.set(levels)
                                if [bool(x) for x in levels] != was_on:  # log when a motor starts or stops
                                    log(f"on: {motors.describe(levels)}")
                                break
                except TimeoutError:
                    reason = f"nothing from live.py for {watchdog:g} s"
                except OSError as e:
                    reason = f"connection error ({e})"
            motors.set(motors.off)
            log(f"{reason}: all pins low")


def test(motors: Motors) -> None:
    """Each zone's motor from strength 1 to 100 over 2 s, then off, Far-Left to Far-Right."""
    n = len(motors.pins)
    for i, (zone, pin) in enumerate(zip(ZONES, motors.pins)):
        log(f"{zone}: GPIO{pin}, duty {motors.duty(1):.0f}% to {motors.duty(100):.0f}%")
        for level in range(1, 101, 5):
            motors.set(tuple(level if j == i else 0 for j in range(n)))
            time.sleep(0.1)
        motors.set(tuple(100 if j == i else 0 for j in range(n)))
        time.sleep(0.3)
        motors.set(motors.off)
        time.sleep(0.4)


def percent(text: str) -> float:
    value = float(text)
    if not 0 <= value <= 100:
        raise argparse.ArgumentTypeError("must be from 0 to 100")
    return value


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1",
                   help="address to listen on (default: this Pi only, reached through the SSH tunnel)")
    p.add_argument("--port", type=int, default=8090)
    p.add_argument("--watchdog", type=float, default=1.0, metavar="S",
                   help="all pins low after S seconds without a line from live.py (default: %(default)s)")
    p.add_argument("--pins", default=",".join(map(str, PINS)),
                   help="BCM GPIO numbers for the zones, Far-Left to Far-Right (default: %(default)s)")
    p.add_argument("--freq", type=float, default=1000, metavar="HZ",
                   help="PWM frequency, 1-10000 Hz (default: %(default)g)")
    p.add_argument("--min-duty", type=percent, default=40, metavar="PCT",
                   help="duty cycle at the weakest strength: enough to start a motor (default: %(default)g)")
    p.add_argument("--max-duty", type=percent, default=75, metavar="PCT",
                   help="duty cycle at full strength: 75%% of 5 V less the ULN2803A's ~1 V drop "
                        "is about 3 V; 100 holds the pin steady high (default: %(default)g)")
    p.add_argument("--test", action="store_true", help="ramp each zone's motor from weak to full, then exit")
    args = p.parse_args()
    pin_list = [int(x) for x in args.pins.split(",")]
    if len(pin_list) != len(ZONES):
        p.error(f"--pins needs {len(ZONES)} numbers, one per zone")
    if args.min_duty > args.max_duty:
        p.error("--min-duty can't be above --max-duty")
    if not 1 <= args.freq <= 10000:
        p.error("--freq must be from 1 to 10000 Hz")

    # Stop cleanly (pins low) on kill or on losing the SSH session; nohup's ignored SIGHUP stays ignored.
    # Only the first signal counts: `uv run` passes a SIGTERM on to this program, so pkill can deliver two,
    # and a second sys.exit() would cut close() short and leave the pins as they were.
    def stop(*_):
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        sys.exit(0)

    for sig in (signal.SIGTERM, signal.SIGHUP):
        if signal.getsignal(sig) != signal.SIG_IGN:
            signal.signal(sig, stop)

    motors = Motors(find_chip(pin_list[0]), pin_list, args.freq, args.min_duty, args.max_duty)
    log("pins: " + ", ".join(f"{zone} GPIO{pin}" for zone, pin in zip(ZONES, pin_list))
        + f"; PWM {args.freq:g} Hz, duty {args.min_duty:g}-{args.max_duty:g}%")
    try:
        if args.test:
            test(motors)
        else:
            serve(motors, args.host, args.port, args.watchdog)
    except KeyboardInterrupt:
        pass
    finally:
        motors.close()
        log("all pins low")


if __name__ == "__main__":
    main()
