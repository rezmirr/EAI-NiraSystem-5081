from requests import session
from har_common import BAUDDATE, DATASET_FILE, FEATURE_COLUMNS, open_serial, read_frame
import argparse
import csv
import os
import time
from datetime import datetime

LABELS = ["Standing", "Walking", "Running"]
WARMUP_S = 5
DISCARD_FIRST = 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="e.g. COM3")
    ap.add_argument("--baud", type=int, default=BAUDDATE)
    ap.add_argument("--label", required=True, choices=LABELS)
    ap.add_argument("--windows", type=int, default=60, help="1 window = 1s")
    ap.add_argument("--grip", default="any")
    ap.add_argument("--out", default=DATASET_FILE)
    args = ap.parse_args()

    # ---- stage 2
    header = ["session", "window_id", "label"] + FEATURE_COLUMNS

    if os.path.exists(args.out):
        with open(args.out, newline="") as f:
            if next(csv.reader(f), None) != header:
                raise SystemExit(f"{args.out} has different columns.")

    # stage 3
    ser = open_serial(args.port, args.baud)
    session = f"{args.label}_{datetime.now():%Y%m%d_%H%M%S}_{args.grip}"
    print(f"\nSession: {session}")
    print(f"\nWindows: {args.windows} (~{args.windows}s)")

    input(f"Press ENTER and START '{args.label}' immediately..")

    # Stage 4
    for s in range(WARMUP_S, 0, -1):
        print(f"keep going, recording starts in {s}s")
        time.sleep(1)
    ser.reset_input_buffer()

    for _ in range(DISCARD_FIRST):
        read_frame(ser)

    # stage 5
    rows, last_id, gaps = [], None, 0

    try:
        while len(rows) < args.windows:
            window_id, feats = read_frame(ser)

            if last_id is not None and window_id != last_id + 1:
                gaps += 1
                print(f"\n  [WARN] window gap {last_id} -> {window_id}")
            last_id = window_id
            rows.append([session, window_id, args.label] + feats)
            print(f"recorded {len(rows):3d}/{args.windows}", end="\r")
    except KeyboardInterrupt:
        print("\n interrupted by user")
    finally:
        ser.close()

    print(f"\nDONE - you can stop '{args.label}' now. gaps= {gaps}")

    if not rows:
        print("\nNothing recorded.")
        return

    # stage 6
    new_file = not os.path.exists(args.out)

    with open(args.out, "a", newline="") as f:
        w = csv.writer(f)
        if (new_file):
            w.writerow(header)
        w.writerows(rows)

    print(f"Saved {len(rows)} windows to {args.out}")


if __name__ == "__main__":
    main()
