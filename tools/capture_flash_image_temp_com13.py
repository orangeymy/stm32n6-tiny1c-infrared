import argparse
import binascii
import math
import re
import struct
import time
from pathlib import Path

import serial
from PIL import Image, ImageDraw, ImageFont


WIDTH = 256
HEIGHT = 192
FRAME_BYTES = WIDTH * HEIGHT * 2
MARKER = b"BEGIN_TINY1C_BINARY\r\n"
TEMP_SCALE = 64.0
KELVIN_OFFSET = 273.15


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
        f.write(
            struct.pack(
                "<IiiHHIIiiII",
                dib_header_size,
                width,
                height,
                1,
                8,
                0,
                pixel_data_size,
                2835,
                2835,
                256,
                0,
            )
        )
        for i in range(256):
            f.write(bytes((i, i, i, 0)))
        padding = bytes(row_stride - width)
        for y in range(height - 1, -1, -1):
            start = y * width
            f.write(pixels[start : start + width])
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


def percentile(values: list[float], percent: float) -> float:
    ordered = sorted(values)
    pos = (len(ordered) - 1) * percent / 100.0
    lo = int(pos)
    hi = min(lo + 1, len(ordered) - 1)
    frac = pos - lo
    return ordered[lo] * (1.0 - frac) + ordered[hi] * frac


def clamp_u8(value: float) -> int:
    return max(0, min(255, int(round(value))))


def temp_palette(level: int) -> tuple[int, int, int]:
    x = level / 255.0
    stops = [
        (0.00, (48, 18, 59)),
        (0.18, (38, 97, 156)),
        (0.36, (36, 155, 184)),
        (0.55, (99, 190, 123)),
        (0.72, (231, 190, 64)),
        (0.88, (220, 96, 39)),
        (1.00, (122, 4, 3)),
    ]
    for (a, ca), (b, cb) in zip(stops, stops[1:]):
        if x <= b:
            f = 0.0 if b == a else (x - a) / (b - a)
            return tuple(clamp_u8(ca[i] + (cb[i] - ca[i]) * f) for i in range(3))
    return stops[-1][1]


def write_temperature_distribution(out_dir: Path, data: bytes) -> Path:
    values = [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]
    temps = [v / TEMP_SCALE - KELVIN_OFFSET if v else float("nan") for v in values]
    valid = [(idx, t) for idx, t in enumerate(temps) if not math.isnan(t)]
    valid_temps = [t for _, t in valid]

    min_idx, min_c = min(valid, key=lambda item: item[1])
    max_idx, max_c = max(valid, key=lambda item: item[1])
    center_idx = (HEIGHT // 2) * WIDTH + (WIDTH // 2)
    center_c = temps[center_idx]
    mean_c = sum(valid_temps) / len(valid_temps)
    p01 = percentile(valid_temps, 1)
    p99 = percentile(valid_temps, 99)

    def temp_level(temp_c: float) -> int:
        if math.isnan(temp_c) or p99 <= p01:
            return 0
        return clamp_u8((temp_c - p01) * 255.0 / (p99 - p01))

    heat = Image.new("RGB", (WIDTH, HEIGHT))
    heat.putdata([temp_palette(temp_level(t)) for t in temps])

    scale = 3
    heat_big = heat.resize((WIDTH * scale, HEIGHT * scale), Image.Resampling.NEAREST)
    pad = 12
    info_h = 72
    bar_w = 34
    canvas = Image.new("RGB", (heat_big.width + bar_w + pad * 3 + 88, heat_big.height + info_h + pad * 2), (18, 18, 18))
    canvas.paste(heat_big, (pad, pad + info_h))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("arial.ttf", 16)
        small = ImageFont.truetype("arial.ttf", 13)
    except Exception:
        font = None
        small = None

    def xy(index: int) -> tuple[int, int]:
        return index % WIDTH, index // WIDTH

    def draw_cross(index: int, color: tuple[int, int, int], radius: int) -> None:
        x, y = xy(index)
        x = pad + x * scale + scale // 2
        y = pad + info_h + y * scale + scale // 2
        draw.line((x - radius, y, x + radius, y), fill=color, width=2)
        draw.line((x, y - radius, x, y + radius), fill=color, width=2)
        draw.rectangle((x - radius, y - radius, x + radius, y + radius), outline=color, width=1)

    draw_cross(max_idx, (255, 255, 255), 12)
    draw_cross(min_idx, (0, 255, 255), 10)
    draw_cross(center_idx, (0, 255, 0), 8)

    bar_x = pad + heat_big.width + pad
    bar_y = pad + info_h
    for y in range(heat_big.height):
        level = 255 - int(y * 255 / max(1, heat_big.height - 1))
        draw.line((bar_x, bar_y + y, bar_x + bar_w, bar_y + y), fill=temp_palette(level))
    draw.rectangle((bar_x, bar_y, bar_x + bar_w, bar_y + heat_big.height), outline=(230, 230, 230))
    for frac, label in [(0.0, p99), (0.5, (p01 + p99) / 2.0), (1.0, p01)]:
        y = bar_y + int(frac * heat_big.height)
        draw.line((bar_x + bar_w, y, bar_x + bar_w + 6, y), fill=(230, 230, 230))
        draw.text((bar_x + bar_w + 10, y - 8), f"{label:.1f} C", fill=(230, 230, 230), font=small)

    draw.text((pad, pad), f"Temp distribution: min {min_c:.2f} C @ {xy(min_idx)}, max {max_c:.2f} C @ {xy(max_idx)}", fill=(255, 255, 255), font=font)
    draw.text((pad, pad + 24), f"center {center_c:.2f} C, mean {mean_c:.2f} C, p1..p99 {p01:.2f}..{p99:.2f} C", fill=(210, 210, 210), font=font)
    draw.text((pad, pad + 48), "markers: white=max, cyan=min, green=center", fill=(180, 180, 180), font=small)

    image_path = out_dir / "flash_temp_distribution.png"
    canvas.save(image_path)
    (out_dir / "temperature_distribution_summary.txt").write_text(
        f"pixels={len(values)} valid={len(valid_temps)}\n"
        f"min_c={min_c:.4f} xy={xy(min_idx)}\n"
        f"max_c={max_c:.4f} xy={xy(max_idx)}\n"
        f"center_c={center_c:.4f} xy={(WIDTH // 2, HEIGHT // 2)}\n"
        f"mean_c={mean_c:.4f}\n"
        f"p01_c={p01:.4f}\n"
        f"p99_c={p99:.4f}\n"
        "formula=Celsius = raw_u16 / 64 - 273.15\n",
        encoding="utf-8",
    )
    return image_path


def read_until(ser: serial.Serial, marker: bytes, timeout_s: float, log: bytearray | None = None) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
            if log is not None:
                log.extend(chunk)
            if marker in buf:
                return bytes(buf)
        else:
            time.sleep(0.003)
    raise TimeoutError(f"timeout waiting for {marker!r}; tail={bytes(buf[-240:])!r}")


def read_exact(ser: serial.Serial, size: int, timeout_s: float, log: bytearray | None = None) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while len(buf) < size and time.monotonic() < deadline:
        chunk = ser.read(size - len(buf))
        if chunk:
            buf.extend(chunk)
            if log is not None:
                log.extend(chunk)
        else:
            time.sleep(0.003)
    if len(buf) != size:
        raise TimeoutError(f"expected {size} bytes, got {len(buf)}")
    return bytes(buf)


def read_some(ser: serial.Serial, timeout_s: float, log: bytearray | None = None) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
            if log is not None:
                log.extend(chunk)
        else:
            time.sleep(0.003)
    return bytes(buf)


def parse_header(header_log: bytes) -> dict[str, int | str]:
    text = header_log.decode(errors="ignore")
    match = re.search(
        r"TINY1C_BIN V1 CMD=0x([0-9A-Fa-f]{2}) WIDTH=(\d+) HEIGHT=(\d+) BYTES=(\d+)(?: SOURCE=([A-Z]+))? CRC32=0x([0-9A-Fa-f]{8})",
        text,
    )
    if not match:
        raise ValueError(f"binary header not found; tail={text[-300:]!r}")
    return {
        "cmd": int(match.group(1), 16),
        "width": int(match.group(2)),
        "height": int(match.group(3)),
        "bytes": int(match.group(4)),
        "source": match.group(5) or "",
        "crc32": int(match.group(6), 16),
    }


def label_for_cmd(cmd: int) -> str:
    if cmd == 0xAA:
        return "image"
    if cmd == 0xCC:
        return "temp"
    return f"cmd_{cmd:02X}"


def receive_binary_frame(ser: serial.Serial, out_dir: Path, log: bytearray) -> tuple[str, Path, Path]:
    header_with_marker = read_until(ser, MARKER, 15.0, log)
    marker_end = header_with_marker.find(MARKER) + len(MARKER)
    header_log = header_with_marker[:marker_end]
    payload = bytearray(header_with_marker[marker_end:])
    meta = parse_header(header_log)

    size = int(meta["bytes"])
    if size != FRAME_BYTES:
        raise ValueError(f"unexpected frame size {size}, expected {FRAME_BYTES}")
    if len(payload) > size:
        raise ValueError(f"received {len(payload) - size} extra bytes after payload start")

    payload.extend(read_exact(ser, size - len(payload), 25.0, log))
    data = bytes(payload)
    read_until(ser, b"END_TINY1C_BINARY", 8.0, log)
    read_some(ser, 0.2, log)

    actual_crc = binascii.crc32(data) & 0xFFFFFFFF
    expected_crc = int(meta["crc32"])
    if actual_crc != expected_crc:
        raise ValueError(f"CRC mismatch: expected 0x{expected_crc:08X}, got 0x{actual_crc:08X}")

    label = label_for_cmd(int(meta["cmd"]))
    raw_path = out_dir / f"flash_{label}.raw"
    low8_path = out_dir / f"flash_{label}_low8.bmp"
    u16_path = out_dir / f"flash_{label}_u16_autostretch.bmp"

    raw_path.write_bytes(data)
    write_bmp_gray8(low8_path, data[0::2])
    low, high = write_bmp_u16_auto(u16_path, data)

    print(f"{label}: {raw_path}")
    print(f"{label}: {low8_path}")
    print(f"{label}: {u16_path} (u16 min={low}, max={high}, crc=0x{actual_crc:08X})")
    if label == "temp":
        dist_path = write_temperature_distribution(out_dir, data)
        print(f"{label}: {dist_path}")
    return label, raw_path, low8_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Write Tiny1-C image/temp frames to STM32 external Flash, read them back, and save images.")
    parser.add_argument("--port", default="COM13")
    parser.add_argument("--baud", type=int, default=1500000)
    parser.add_argument("--out", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\16_flash_image_temp_20260630"))
    parser.add_argument("--skip-write", action="store_true", help="Only send P to read/export existing Flash slots.")
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    log = bytearray()

    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        time.sleep(0.3)
        ser.reset_input_buffer()
        if not args.skip_write:
            print("Sending 'a': capture image+temp and write both Flash slots...")
            ser.write(b"a")
            read_until(ser, b"[Flash] capture+write image and temp done", 90.0, log)
            read_some(ser, 0.5, log)

        print("Sending 'P': read back image+temp from Flash and export both binaries...")
        ser.write(b"P")
        first = receive_binary_frame(ser, args.out, log)
        second = receive_binary_frame(ser, args.out, log)
        read_some(ser, 0.5, log)

    log_path = args.out / "flash_image_temp_capture_log.bin"
    log_path.write_bytes(log)
    summary = args.out / "summary.txt"
    summary.write_text(
        "Flash image/temp roundtrip\n"
        f"port={args.port} baud={args.baud}\n"
        f"frames={first[0]},{second[0]}\n"
        f"log={log_path}\n",
        encoding="utf-8",
    )
    print(f"log: {log_path}")
    print(f"summary: {summary}")


if __name__ == "__main__":
    main()
