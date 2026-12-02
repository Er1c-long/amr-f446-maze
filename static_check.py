"""Verify the AMR stationary pose on a bench. The only commands are STOP and RESET."""
import argparse
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from time import monotonic

import serial


FIELDS = {"P": 14, "N": 15, "D": 7}
DURATION_MS = 30_000


def decode(line):
    kind, *fields = line.split(",")
    if len(fields) != FIELDS.get(kind):
        return None
    try:
        return kind, tuple(map(int, fields))
    except ValueError:
        return None


def read_frames(port, log, seconds):
    deadline = monotonic() + seconds
    while monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="backslashreplace").rstrip("\r\n")
        log.write(f"{datetime.now().isoformat(timespec='milliseconds')} {line}\n")
        frame = decode(line)
        if frame and raw.endswith(b"\n"):
            yield frame


def send_and_check(port, log, cmd, code):
    log.write(f"{datetime.now().isoformat(timespec='milliseconds')} TX {cmd}\n")
    port.write((cmd + "\n").encode("ascii"))
    for kind, row in read_frames(port, log, 6):
        if kind == "N" and row[9:12] == (0, code, 1):
            print(f"{cmd} accepted, armed=0", flush=True)
            return
    raise RuntimeError(f"No accepted {cmd} acknowledgement. Check the AMR firmware and COM port.")


def capture(port, log):
    saw = set()
    for kind, row in read_frames(port, log, 12):
        saw.add(kind)
        if saw == FIELDS.keys():
            break
    else:
        raise RuntimeError("Incomplete P/N/D stream. Check COM5, Bluetooth and AMR firmware.")
    send_and_check(port, log, "STOP", 2)
    send_and_check(port, log, "RESET", 3)
    send_and_check(port, log, "STOP", 2)
    for kind, row in read_frames(port, log, 15):
        if kind == "D" and row[5] == 1:
            break
    else:
        raise RuntimeError("IMU is not ready. Keep the robot still during startup.")
    print("Recording 30 s. Keep the chassis and both wheels still.", flush=True)
    rows = defaultdict(list)
    first_tick = tick = None
    for kind, row in read_frames(port, log, 45):
        if kind == "P":
            if first_tick is None:
                first_tick = row[0]
            elif row[0] <= tick:
                raise RuntimeError("MCU clock stopped or restarted during the test.")
            tick = row[0]
        if tick is None:
            continue
        rows[kind].append((tick, row))
        if tick - first_tick >= DURATION_MS:
            return rows
    raise RuntimeError("No complete 30-second MCU window. Check the raw log for a telemetry gap.")


def evaluate(rows):
    errors = []
    if any(not rows[k] for k in FIELDS):
        return ["missing P, N or D frames"]
    p, n, d = ([r for _, r in rows[k]] for k in ("P", "N", "D"))
    start, end = p[0][0], p[-1][0]
    if end - start < DURATION_MS:
        errors.append("insufficient sample duration")
    for k in FIELDS:
        ticks = [start] + [t for t, _ in rows[k]] + [end]
        if any(b - a > 1000 or b < a for a, b in zip(ticks, ticks[1:])):
            errors.append(f"{k} telemetry gap or clock reversal")
    def bounds(samples, i):
        return min(r[i] for r in samples), max(r[i] for r in samples)
    print(f"P/N/D samples {len(p)}/{len(n)}/{len(d)}, MCU window {end-start} ms")
    print(f"x_mm {bounds(p,1)}, y_mm {bounds(p,2)}, heading_mrad {bounds(p,3)}")
    print(f"Encoder L/R {bounds(d,0)} / {bounds(d,1)}, speed mm/s {bounds(d,2)} / {bounds(d,3)}")
    print(f"IMU {p[0][8]} -> {p[-1][8]}, lidar {p[0][9]} -> {p[-1][9]}")
    print(f"ICP accepted {n[0][4]} -> {n[-1][4]}, map revision {n[0][1]} -> {n[-1][1]}")
    if any(r[1:4] != (0, 0, 1570) for r in p):
        errors.append("pose moved or RESET origin was not applied")
    if any(r[4:6] != (0, 0) for r in p) or any(r[9:12] != (0, 2, 1) for r in n):
        errors.append("controller, disarm or STOP status changed")
    if any(r[:2] != d[0][:2] or r[2:4] != (0, 0) for r in d):
        errors.append("wheel counts or speeds changed")
    if any(r[5] != 1 or r[6] != d[0][6] for r in d):
        errors.append("IMU readiness or error count changed")
    for index, name in ((8, "IMU"), (9, "lidar")):
        last_value, last_change = p[0][index], start
        for r in p[1:]:
            if r[index] < last_value or r[0] - last_change > 1000:
                errors.append(f"{name} counter reset or stalled")
                break
            if r[index] > last_value:
                last_value, last_change = r[index], r[0]
    if any(r[4] != n[0][4] for r in n) or n[-1][1] <= n[0][1]:
        errors.append("unexpected ICP adjustment or no map updates")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    args = parser.parse_args()
    log_path = Path(__file__).resolve().with_name(f"pose-static-{datetime.now():%Y%m%d-%H%M%S-%f}.txt")
    print(f"Port {args.port}, log {log_path}", flush=True)
    with log_path.open("x", encoding="utf-8", buffering=1) as log:
        try:
            with serial.Serial(args.port, 115200, timeout=.25, write_timeout=1) as port:
                errors = evaluate(capture(port, log))
            result = "STATIC PASS" if not errors else "STATIC FAIL - " + " / ".join(errors)
            exit_code = int(bool(errors))
        except (OSError, RuntimeError) as exc:
            result, exit_code = f"STATIC INCOMPLETE - {exc}", 1
        log.write(result + "\n")
        print(result)
        return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
