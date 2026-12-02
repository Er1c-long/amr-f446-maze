"""Field runner for the official five-by-five maze. Logs raw telemetry."""
import argparse
import time
from datetime import datetime
from pathlib import Path

from static_check import decode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("cells", nargs=4, type=int, choices=range(5), metavar="cell")
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--check", action="store_true", help="configure cells without arming")
    args = parser.parse_args()
    sx, sy, gx, gy = args.cells
    if (sx, sy) == (gx, gy):
        parser.error("Start and exit must differ")
    import serial
    path = Path(__file__).with_name(datetime.now().strftime("maze-%Y%m%d-%H%M%S-%f.txt"))
    with serial.Serial(args.port, 115200, timeout=.2, write_timeout=.4) as port, path.open("x", encoding="utf-8", buffering=1) as log:
        def frames(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                raw = port.readline()
                if not raw:
                    yield None, ()
                if raw:
                    line = raw.decode("ascii", errors="replace").strip()
                    print(time.time(), line, file=log)
                    frame = decode(line)
                    if frame:
                        yield frame

        def command(line, code, armed):
            port.write((line + "\n").encode("ascii"))
            print(time.time(), "TX", line, file=log)
            for kind, row in frames(2):
                if kind == "N" and row[10] == code:
                    if row[9:12] != (armed, code, 1):
                        raise RuntimeError(f"{line} rejected")
                    return
            raise RuntimeError(f"{line} timeout")

        print("Log:", path, flush=True)
        try:
            command("STOP", 2, 0)
            command(f"HOME {sx} {sy}", 19, 0)
            command(f"GOAL {gx} {gy}", 8, 0)
            first = last = None
            for kind, row in frames(3):
                if kind == "P":
                    if row[5]:
                        raise RuntimeError(f"Board fault {row[5]}")
                    if first is None:
                        first = row
                    last = row
            if last is None or abs(last[1]-(sx+.5)*700)>15 or abs(last[2]-(sy+.5)*700)>15:
                raise RuntimeError("Start pose unconfirmed")
            print("Pose (mm), IMU delta, lidar delta:", last[1:3],last[8]-first[8],last[9]-first[9],flush=True)
            if last[8]<=first[8] or last[9]<=first[9]:
                raise RuntimeError("Waiting for live IMU and lidar")
            if args.check:
                return
            while input("On the start cell facing +Y? Type START to drive, Ctrl+C to cancel: ").strip() != "START":
                print("Waiting for START. Motors locked.", flush=True)
            command("ARM", 4, 1)
            command("START", 5, 1)
            previous = None
            last_frame = time.monotonic()
            for kind,row in frames(250):
                if time.monotonic()-last_frame>2:
                    raise RuntimeError("Telemetry interrupted")
                if kind=="P" and row[5]:
                    raise RuntimeError(f"Fault {row[5]}")
                if kind=="N":
                    last_frame=time.monotonic()
                    if previous!=row[0]:
                        print("Navigation state",row[0],"out/return ms",row[7:9],flush=True)
                        previous=row[0]
                    if row[0]==5:
                        print("Finished");return
                    if row[0] in (6,7):
                        raise RuntimeError("Navigation stopped")
            raise RuntimeError("Run timeout")
        finally:
            port.write(b"STOP\n")
            print(time.time(), "TX STOP", file=log)


if __name__=="__main__":
    main()
