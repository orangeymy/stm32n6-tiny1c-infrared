import argparse
import re
import struct
import time
from pathlib import Path

import serial


WIDTH = 256
HEIGHT = 192
FRAME_BYTES = WIDTH * HEIGHT * 2


def write_bmp_gray8(path: Path, data: bytes) -> tuple[int, int, int]:
    values = [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]
    nonzero = [v for v in values if v != 0]
    low = min(nonzero) if nonzero else 0
    high = max(nonzero) if nonzero else 0

    if high > low:
        pixels = [0 if v == 0 else max(0, min(255, (v - low) * 255 // (high - low))) for v in values]
    else:
        pixels = [128 if v else 0 for v in values]

    row_stride = (WIDTH + 3) & ~3
    pixel_data_size = row_stride * HEIGHT
    palette_size = 256 * 4
    file_header_size = 14
    dib_header_size = 40
    pixel_offset = file_header_size + dib_header_size + palette_size
    file_size = pixel_offset + pixel_data_size

    with path.open("wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", file_size, 0, 0, pixel_offset))
        f.write(struct.pack("<IiiHHIIiiII", dib_header_size, WIDTH, HEIGHT, 1, 8, 0,
                            pixel_data_size, 2835, 2835, 256, 0))
        for i in range(256):
            f.write(bytes((i, i, i, 0)))
        padding = bytes(row_stride - WIDTH)
        for y in range(HEIGHT - 1, -1, -1):
            start = y * WIDTH
            f.write(bytes(pixels[start:start + WIDTH]))
            f.write(padding)

    return len(values), low, high


def read_until_text(ser: serial.Serial, marker: bytes, timeout_s: float) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
            if marker in buf:
                return bytes(buf)
    raise TimeoutError(f"Timeout waiting for {marker!r}. Last data: {bytes(buf[-200:])!r}")


def dump_frame(ser: serial.Serial, frame_cmd: bytes, label: str, out_dir: Path) -> None:
    ser.reset_input_buffer()
    ser.write(frame_cmd)
    print(f"Sent {frame_cmd!r}, waiting for frame read...")
    read_log = read_until_text(ser, b"saved frame buffer", 20.0)
    print(read_log.decode(errors="ignore"))

    ser.reset_input_buffer()
    ser.write(b"d")
    print("Sent b'd', receiving HEX dump...")
    dump_log = read_until_text(ser, b"END_TINY1C_FRAME", 40.0)
    time.sleep(0.2)
    dump_log += ser.read(ser.in_waiting or 0)

    log_path = out_dir / f"capture_{label}.log"
    raw_path = out_dir / f"capture_{label}.raw"
    bmp_path = out_dir / f"capture_{label}.bmp"
    log_path.write_bytes(read_log + dump_log)

    text = dump_log.decode(errors="ignore")
    begin = text.find("BEGIN_TINY1C_FRAME")
    end = text.find("END_TINY1C_FRAME")
    if begin < 0 or end <= begin:
        raise ValueError(f"Frame markers not found in {log_path}")

    payload = text[begin + len("BEGIN_TINY1C_FRAME"):end]
    hex_str = "".join(re.findall(r"[0-9A-Fa-f]+", payload))
    data = bytes.fromhex(hex_str)
    if len(data) != FRAME_BYTES:
        raise ValueError(f"{label}: expected {FRAME_BYTES} bytes, got {len(data)} bytes")

    raw_path.write_bytes(data)
    count, low, high = write_bmp_gray8(bmp_path, data)
    print(f"Wrote {raw_path}")
    print(f"Wrote {bmp_path}")
    print(f"{label}: pixels={count} min={low} max={high}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Capture Tiny1-C frame from STM32 UART.")
    parser.add_argument("--port", default="COM13")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果"))
    parser.add_argument("--mode", choices=["image", "temp", "both"], default="both")
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        time.sleep(0.3)
        ser.reset_input_buffer()
        if args.mode in ("image", "both"):
            dump_frame(ser, b"s", "image", args.out)
        if args.mode in ("temp", "both"):
            dump_frame(ser, b"t", "temp", args.out)


if __name__ == "__main__":
    main()
