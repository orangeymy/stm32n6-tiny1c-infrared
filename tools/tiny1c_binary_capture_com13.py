import argparse
import binascii
import re
import struct
import time
from pathlib import Path

import serial


WIDTH = 256
HEIGHT = 192
FRAME_BYTES = WIDTH * HEIGHT * 2


def write_bmp_gray8(path: Path, pixels: bytes, width: int = WIDTH, height: int = HEIGHT) -> None:
    row_stride = (width + 3) & ~3
    pixel_data_size = row_stride * height
    palette_size = 256 * 4
    file_header_size = 14
    dib_header_size = 40
    pixel_offset = file_header_size + dib_header_size + palette_size
    file_size = pixel_offset + pixel_data_size

    with path.open("wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", file_size, 0, 0, pixel_offset))
        f.write(struct.pack("<IiiHHIIiiII", dib_header_size, width, height, 1, 8, 0,
                            pixel_data_size, 2835, 2835, 256, 0))
        for i in range(256):
            f.write(bytes((i, i, i, 0)))
        padding = bytes(row_stride - width)
        for y in range(height - 1, -1, -1):
            start = y * width
            f.write(pixels[start:start + width])
            f.write(padding)


def write_bmp_u16_auto(path: Path, data: bytes) -> tuple[int, int]:
    values = [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]
    nonzero = [v for v in values if v != 0]
    low = min(nonzero) if nonzero else 0
    high = max(nonzero) if nonzero else 0

    if high > low:
        pixels = bytes(0 if v == 0 else max(0, min(255, (v - low) * 255 // (high - low))) for v in values)
    else:
        pixels = bytes(128 if v else 0 for v in values)

    write_bmp_gray8(path, pixels)
    return low, high


def read_some(ser: serial.Serial, timeout_s: float) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.005)
    return bytes(buf)


def read_until(ser: serial.Serial, marker: bytes, timeout_s: float) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
            if marker in buf:
                return bytes(buf)
        else:
            time.sleep(0.005)
    raise TimeoutError(f"timeout waiting for {marker!r}; tail={bytes(buf[-200:])!r}")


def read_exact(ser: serial.Serial, size: int, timeout_s: float) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while len(buf) < size and time.monotonic() < deadline:
        chunk = ser.read(size - len(buf))
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.005)
    if len(buf) != size:
        raise TimeoutError(f"expected {size} bytes, got {len(buf)}")
    return bytes(buf)


def parse_header(log: bytes) -> dict[str, int]:
    text = log.decode(errors="ignore")
    match = re.search(
        r"TINY1C_BIN V1 CMD=0x([0-9A-Fa-f]{2}) WIDTH=(\d+) HEIGHT=(\d+) BYTES=(\d+) CRC32=0x([0-9A-Fa-f]{8})",
        text,
    )
    if not match:
        raise ValueError(f"binary header not found; tail={text[-300:]!r}")
    return {
        "cmd": int(match.group(1), 16),
        "width": int(match.group(2)),
        "height": int(match.group(3)),
        "bytes": int(match.group(4)),
        "crc32": int(match.group(5), 16),
    }


def capture_one(ser: serial.Serial, command: bytes, label: str, out_dir: Path) -> None:
    ser.reset_input_buffer()
    ser.write(command)
    print(f"Sent {command!r}, waiting for STM32 frame read...")
    read_log = read_until(ser, b"saved frame buffer", 25.0)
    print(read_log.decode(errors="ignore"))

    ser.reset_input_buffer()
    ser.write(b"b")
    marker = b"BEGIN_TINY1C_BINARY\r\n"
    header_with_marker = read_until(ser, marker, 8.0)
    marker_end = header_with_marker.find(marker) + len(marker)
    header_log = header_with_marker[:marker_end]
    payload = bytearray(header_with_marker[marker_end:])
    meta = parse_header(header_log)

    size = meta["bytes"]
    print(f"Receiving binary payload: {size} bytes, crc32=0x{meta['crc32']:08X}")
    if len(payload) > size:
        raise ValueError(f"received {len(payload) - size} unexpected bytes after payload start")
    payload.extend(read_exact(ser, size - len(payload), 20.0))
    data = bytes(payload)
    trailer = read_until(ser, b"END_TINY1C_BINARY", 5.0)
    trailer += read_some(ser, 0.2)

    actual_crc = binascii.crc32(data) & 0xFFFFFFFF
    if actual_crc != meta["crc32"]:
        raise ValueError(f"CRC mismatch: expected 0x{meta['crc32']:08X}, got 0x{actual_crc:08X}")

    raw_path = out_dir / f"binary_{label}.raw"
    log_path = out_dir / f"binary_{label}.log"
    bmp_path = out_dir / f"binary_{label}.bmp"
    y_path = out_dir / f"binary_{label}_yonly.bmp"

    raw_path.write_bytes(data)
    log_path.write_bytes(read_log + header_log + trailer)

    if label == "image":
        y_pixels = data[0::2]
        write_bmp_gray8(y_path, y_pixels)
        print(f"Wrote {y_path}")
    low, high = write_bmp_u16_auto(bmp_path, data)
    print(f"Wrote {raw_path}")
    print(f"Wrote {bmp_path} (u16 auto min={low}, max={high})")
    print(f"CRC OK: 0x{actual_crc:08X}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Capture Tiny1-C binary frame from STM32 UART.")
    parser.add_argument("--port", default="COM13")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "binary_capture")
    parser.add_argument("--mode", choices=["image", "temp", "both"], default="both")
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        time.sleep(0.3)
        if args.mode in ("image", "both"):
            capture_one(ser, b"s", "image", args.out)
        if args.mode in ("temp", "both"):
            capture_one(ser, b"t", "temp", args.out)


if __name__ == "__main__":
    main()
