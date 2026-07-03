import argparse
import binascii
import queue
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import serial
from PIL import Image, ImageDraw, ImageFont, ImageTk
import tkinter as tk


WIDTH = 256
HEIGHT = 192
FRAME_BYTES = WIDTH * HEIGHT * 2
TEMP_SCALE = 64.0
KELVIN_OFFSET = 273.15


@dataclass
class CaptureResult:
    index: int
    image: Image.Image
    summary: str
    paths: list[Path]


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
            time.sleep(0.003)
    raise TimeoutError(f"timeout waiting for {marker!r}; tail={bytes(buf[-160:])!r}")


def read_exact(ser: serial.Serial, size: int, timeout_s: float) -> bytes:
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while len(buf) < size and time.monotonic() < deadline:
        chunk = ser.read(size - len(buf))
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.003)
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
        raise ValueError(f"binary header not found; tail={text[-240:]!r}")
    return {
        "cmd": int(match.group(1), 16),
        "width": int(match.group(2)),
        "height": int(match.group(3)),
        "bytes": int(match.group(4)),
        "crc32": int(match.group(5), 16),
    }


def capture_saved_binary(ser: serial.Serial) -> bytes:
    ser.reset_input_buffer()
    ser.write(b"b")
    marker = b"BEGIN_TINY1C_BINARY\r\n"
    header_with_marker = read_until(ser, marker, 8.0)
    marker_end = header_with_marker.find(marker) + len(marker)
    header_log = header_with_marker[:marker_end]
    payload = bytearray(header_with_marker[marker_end:])
    meta = parse_header(header_log)
    size = meta["bytes"]
    if size != FRAME_BYTES:
        raise ValueError(f"unexpected frame size {size}, expected {FRAME_BYTES}")
    if len(payload) > size:
        raise ValueError(f"received {len(payload) - size} unexpected bytes after payload start")
    payload.extend(read_exact(ser, size - len(payload), 20.0))
    trailer = read_until(ser, b"END_TINY1C_BINARY", 5.0)
    actual_crc = binascii.crc32(payload) & 0xFFFFFFFF
    if actual_crc != meta["crc32"]:
        raise ValueError(f"CRC mismatch: expected 0x{meta['crc32']:08X}, got 0x{actual_crc:08X}")
    return bytes(payload)


def capture_frame(ser: serial.Serial, command: bytes) -> bytes:
    ser.reset_input_buffer()
    ser.write(command)
    read_until(ser, b"saved frame buffer", 25.0)
    return capture_saved_binary(ser)


def temp_c(raw: int) -> float:
    return raw / TEMP_SCALE - KELVIN_OFFSET


def percentile(values: list[float], pct: float) -> float:
    ordered = sorted(values)
    pos = (len(ordered) - 1) * pct / 100.0
    lo = int(pos)
    hi = min(lo + 1, len(ordered) - 1)
    frac = pos - lo
    return ordered[lo] * (1.0 - frac) + ordered[hi] * frac


def clamp_u8(value: float) -> int:
    return max(0, min(255, int(round(value))))


def iron_color(level: int) -> tuple[int, int, int]:
    x = level / 255.0
    if x < 0.25:
        r, g, b = 0, 0, 80 + 700 * x
    elif x < 0.50:
        r, g, b = 700 * (x - 0.25), 0, 255 - 260 * (x - 0.25)
    elif x < 0.75:
        r, g, b = 180 + 300 * (x - 0.50), 420 * (x - 0.50), 80 - 320 * (x - 0.50)
    else:
        r, g, b = 255, 105 + 600 * (x - 0.75), 1020 * (x - 0.75)
    return clamp_u8(r), clamp_u8(g), clamp_u8(b)


def image_from_raw(data: bytes) -> Image.Image:
    y = bytes(data[0::2])
    return Image.frombytes("L", (WIDTH, HEIGHT), y).convert("RGB")


def temp_image_from_raw(data: bytes) -> tuple[Image.Image, dict[str, object]]:
    raw = [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]
    temps = [temp_c(v) if v else float("nan") for v in raw]
    valid = [(idx, temps[idx]) for idx, v in enumerate(raw) if v != 0]
    valid_temps = [v for _, v in valid]
    p01 = percentile(valid_temps, 1)
    p99 = percentile(valid_temps, 99)
    max_idx, max_c = max(valid, key=lambda item: item[1])
    min_idx, min_c = min(valid, key=lambda item: item[1])
    center_idx = (HEIGHT // 2) * WIDTH + WIDTH // 2
    center_c = temps[center_idx]

    pixels = []
    for value in temps:
        if value != value or p99 <= p01:
            level = 0
        else:
            level = clamp_u8((value - p01) * 255.0 / (p99 - p01))
        pixels.append(iron_color(level))
    img = Image.new("RGB", (WIDTH, HEIGHT))
    img.putdata(pixels)
    stats = {
        "max_xy": (max_idx % WIDTH, max_idx // WIDTH),
        "max_c": max_c,
        "min_xy": (min_idx % WIDTH, min_idx // WIDTH),
        "min_c": min_c,
        "center_xy": (WIDTH // 2, HEIGHT // 2),
        "center_c": center_c,
        "valid": len(valid_temps),
    }
    return img, stats


def draw_cross(draw: ImageDraw.ImageDraw, xy: tuple[int, int], color: tuple[int, int, int], radius: int) -> None:
    x, y = xy
    draw.line((x - radius, y, x + radius, y), fill=color, width=2)
    draw.line((x, y - radius, x, y + radius), fill=color, width=2)
    draw.rectangle((x - radius, y - radius, x + radius, y + radius), outline=color, width=1)


def annotate(img: Image.Image, stats: dict[str, object] | None, title: str) -> Image.Image:
    out = img.copy()
    draw = ImageDraw.Draw(out)
    draw.rectangle((0, 0, WIDTH - 1, 20), fill=(0, 0, 0))
    draw.text((4, 4), title, fill=(255, 255, 255))
    if stats:
        draw_cross(draw, stats["max_xy"], (255, 0, 0), 9)
        draw_cross(draw, stats["min_xy"], (0, 255, 255), 7)
        draw_cross(draw, stats["center_xy"], (0, 255, 0), 6)
    return out


def compose_preview(image_raw: bytes | None, temp_raw: bytes | None, index: int) -> tuple[Image.Image, str]:
    stats = None
    panels = []
    if image_raw is not None:
        image_panel = image_from_raw(image_raw)
        panels.append(("image", image_panel))
    if temp_raw is not None:
        temp_panel, stats = temp_image_from_raw(temp_raw)
        panels.append(("temp", temp_panel))

    annotated = []
    for label, panel in panels:
        annotated.append(annotate(panel, stats, label))

    if not annotated:
        raise ValueError("no panels to preview")
    if len(annotated) == 1:
        out = annotated[0]
    else:
        gap = 8
        out = Image.new("RGB", (WIDTH * 2 + gap, HEIGHT), (24, 24, 24))
        out.paste(annotated[0], (0, 0))
        out.paste(annotated[1], (WIDTH + gap, 0))

    if stats:
        summary = (
            f"frame {index}: max {stats['max_c']:.2f} C @ {stats['max_xy']}, "
            f"min {stats['min_c']:.2f} C @ {stats['min_xy']}, "
            f"center {stats['center_c']:.2f} C"
        )
    else:
        summary = f"frame {index}: image only"
    return out, summary


def producer(args: argparse.Namespace, out_q: queue.Queue, stop: threading.Event) -> None:
    args.out.mkdir(parents=True, exist_ok=True)
    try:
        with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
            time.sleep(0.3)
            index = 1
            while not stop.is_set() and (args.frames <= 0 or index <= args.frames):
                start = time.monotonic()
                image_raw = None
                temp_raw = None
                if args.mode in ("image", "both"):
                    image_raw = capture_frame(ser, b"s")
                if args.mode in ("temp", "both"):
                    temp_raw = capture_frame(ser, b"t")
                preview, summary = compose_preview(image_raw, temp_raw, index)
                paths = []
                if image_raw is not None:
                    p = args.out / f"live_{index:04d}_image.raw"
                    p.write_bytes(image_raw)
                    paths.append(p)
                if temp_raw is not None:
                    p = args.out / f"live_{index:04d}_temp.raw"
                    p.write_bytes(temp_raw)
                    paths.append(p)
                png = args.out / f"live_{index:04d}_preview.png"
                preview.save(png)
                paths.append(png)
                elapsed = time.monotonic() - start
                out_q.put(CaptureResult(index, preview, f"{summary} | {elapsed:.1f}s", paths))
                index += 1
    except Exception as exc:
        out_q.put(exc)


def run_window(args: argparse.Namespace) -> None:
    out_q: queue.Queue = queue.Queue()
    stop = threading.Event()
    worker = threading.Thread(target=producer, args=(args, out_q, stop), daemon=True)
    worker.start()

    root = tk.Tk()
    root.title("Tiny1-C Live Preview")
    status = tk.StringVar(value="Starting capture...")
    label = tk.Label(root)
    label.pack()
    text = tk.Label(root, textvariable=status, anchor="w", justify="left")
    text.pack(fill="x")
    photo_ref = {"image": None}

    def poll() -> None:
        try:
            while True:
                item = out_q.get_nowait()
                if isinstance(item, Exception):
                    status.set(f"Error: {item}")
                    stop.set()
                    continue
                image = item.image.resize((item.image.width * 2, item.image.height * 2))
                photo = ImageTk.PhotoImage(image)
                photo_ref["image"] = photo
                label.configure(image=photo)
                status.set(item.summary)
        except queue.Empty:
            pass
        if not stop.is_set():
            root.after(200, poll)

    def on_close() -> None:
        stop.set()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.after(200, poll)
    root.mainloop()


def run_no_window(args: argparse.Namespace) -> None:
    out_q: queue.Queue = queue.Queue()
    stop = threading.Event()
    producer(args, out_q, stop)
    while not out_q.empty():
        item = out_q.get()
        if isinstance(item, Exception):
            raise item
        print(item.summary)
        for path in item.paths:
            print(f"Wrote {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Tiny1-C slow live preview over UART binary dump.")
    parser.add_argument("--port", default="COM13")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--mode", choices=["image", "temp", "both"], default="both")
    parser.add_argument("--frames", type=int, default=0, help="0 means run until window is closed.")
    parser.add_argument("--out", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\live_preview"))
    parser.add_argument("--no-window", action="store_true")
    args = parser.parse_args()

    if args.no_window:
        if args.frames <= 0:
            args.frames = 1
        run_no_window(args)
    else:
        run_window(args)


if __name__ == "__main__":
    main()
