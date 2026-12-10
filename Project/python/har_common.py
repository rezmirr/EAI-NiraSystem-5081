from os import error
import time
import serial

CHANNELS = ["amag", "gmag"]
FEATS = ["mean", "std", "min", "max", "range", "rms", "mcr"]
FEATURE_COLUMNS = [f"{c}_{f}" for c in CHANNELS for f in FEATS]
FEATURE_LEN = len(FEATURE_COLUMNS)

DATASET_FILE = "dataset.csv"
BAUDDATE = 115200


def parse_frame(line):
    parts = line.strip().split(",")

    if len(parts) != FEATURE_LEN + 2 or parts[0] != "START":
        return None

    try:
        window_id = int(parts[1])
        feats = [float(v) for v in parts[2:]]
    except ValueError:
        return None

    return window_id, feats


def open_serial(port, baud=BAUDDATE):
    ser = serial.serial_for_url(port, baud, timeout=2)
    time.sleep(0.5)
    ser.reset_input_buffer()
    return ser


def read_frame(ser, max_wait_s=5.0):
    t0 = time.time()
    while time.time() - t0 < max_wait_s:
        raw = ser.readline()
        if not raw:
            continue

        frame = parse_frame(raw.decode("ascii", errors="ignore"))

        if frame is not None:
            return frame

    raise TimeoutError(
        "No valid frame received."
    )
