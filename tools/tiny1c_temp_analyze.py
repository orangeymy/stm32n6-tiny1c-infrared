import argparse
import csv
import json
import math
import statistics
import struct
from pathlib import Path


WIDTH = 256
HEIGHT = 192
PIXELS = WIDTH * HEIGHT
TEMP_SCALE = 64.0
KELVIN_OFFSET = 273.15


def read_temp_raw(path: Path) -> list[int]:
    data = path.read_bytes()
    expected = PIXELS * 2
    if len(data) != expected:
        raise ValueError(f"expected {expected} bytes, got {len(data)} bytes: {path}")
    return [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]


def temp_c_from_raw(raw: int) -> float:
    return raw / TEMP_SCALE - KELVIN_OFFSET


def percentile(values: list[float], pct: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    pos = (len(ordered) - 1) * pct / 100.0
    lo = math.floor(pos)
    hi = math.ceil(pos)
    if lo == hi:
        return ordered[lo]
    frac = pos - lo
    return ordered[lo] * (1.0 - frac) + ordered[hi] * frac


def clamp_u8(value: float) -> int:
    return max(0, min(255, int(round(value))))


def normalize(value: float, low: float, high: float) -> int:
    if high <= low:
        return 128
    return clamp_u8((value - low) * 255.0 / (high - low))


def iron_color(t: int) -> tuple[int, int, int]:
    x = t / 255.0
    if x < 0.25:
        r = 0
        g = 0
        b = 80 + 700 * x
    elif x < 0.50:
        r = 700 * (x - 0.25)
        g = 0
        b = 255 - 260 * (x - 0.25)
    elif x < 0.75:
        r = 180 + 300 * (x - 0.50)
        g = 420 * (x - 0.50)
        b = 80 - 320 * (x - 0.50)
    else:
        r = 255
        g = 105 + 600 * (x - 0.75)
        b = 0 + 1020 * (x - 0.75)
    return clamp_u8(r), clamp_u8(g), clamp_u8(b)


def write_bmp_gray8(path: Path, pixels: list[int], width: int = WIDTH, height: int = HEIGHT) -> None:
    row_stride = (width + 3) & ~3
    pixel_data_size = row_stride * height
    palette_size = 256 * 4
    file_header_size = 14
    dib_header_size = 40
    pixel_offset = file_header_size + dib_header_size + palette_size
    file_size = pixel_offset + pixel_data_size
    padding = bytes(row_stride - width)

    with path.open("wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", file_size, 0, 0, pixel_offset))
        f.write(struct.pack("<IiiHHIIiiII", dib_header_size, width, height, 1, 8, 0,
                            pixel_data_size, 2835, 2835, 256, 0))
        for i in range(256):
            f.write(bytes((i, i, i, 0)))
        for y in range(height - 1, -1, -1):
            start = y * width
            f.write(bytes(pixels[start:start + width]))
            f.write(padding)


def write_bmp_rgb24(path: Path, pixels: list[tuple[int, int, int]], width: int = WIDTH, height: int = HEIGHT) -> None:
    row_stride = (width * 3 + 3) & ~3
    pixel_data_size = row_stride * height
    file_header_size = 14
    dib_header_size = 40
    pixel_offset = file_header_size + dib_header_size
    file_size = pixel_offset + pixel_data_size
    padding = bytes(row_stride - width * 3)

    with path.open("wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", file_size, 0, 0, pixel_offset))
        f.write(struct.pack("<IiiHHIIiiII", dib_header_size, width, height, 1, 24, 0,
                            pixel_data_size, 2835, 2835, 0, 0))
        for y in range(height - 1, -1, -1):
            start = y * width
            for r, g, b in pixels[start:start + width]:
                f.write(bytes((b, g, r)))
            f.write(padding)


def write_csv(path: Path, raw_values: list[int], temp_values: list[float]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y", "raw_u16", "temp_c"])
        for idx, raw in enumerate(raw_values):
            x = idx % WIDTH
            y = idx // WIDTH
            temp = temp_values[idx]
            writer.writerow([x, y, raw, f"{temp:.4f}" if raw else ""])


def analyze(raw_values: list[int]) -> tuple[list[float], dict[str, object]]:
    temp_values = [temp_c_from_raw(v) if v else float("nan") for v in raw_values]
    valid = [(idx, raw_values[idx], temp_values[idx]) for idx in range(len(raw_values)) if raw_values[idx] != 0]
    valid_temps = [item[2] for item in valid]
    if not valid_temps:
        raise ValueError("no valid non-zero temperature pixels")

    max_item = max(valid, key=lambda item: item[2])
    min_item = min(valid, key=lambda item: item[2])
    center_idx = (HEIGHT // 2) * WIDTH + (WIDTH // 2)

    stats = {
        "width": WIDTH,
        "height": HEIGHT,
        "pixels": PIXELS,
        "valid_pixels": len(valid_temps),
        "zero_pixels": PIXELS - len(valid_temps),
        "unit_assumption": "temp_c = raw_u16 / 64 - 273.15",
        "min_c": round(min_item[2], 4),
        "min_xy": [min_item[0] % WIDTH, min_item[0] // WIDTH],
        "max_c": round(max_item[2], 4),
        "max_xy": [max_item[0] % WIDTH, max_item[0] // WIDTH],
        "mean_c": round(statistics.fmean(valid_temps), 4),
        "median_c": round(statistics.median(valid_temps), 4),
        "p01_c": round(percentile(valid_temps, 1), 4),
        "p05_c": round(percentile(valid_temps, 5), 4),
        "p95_c": round(percentile(valid_temps, 95), 4),
        "p99_c": round(percentile(valid_temps, 99), 4),
        "center_c": round(temp_values[center_idx], 4) if raw_values[center_idx] else None,
        "center_xy": [WIDTH // 2, HEIGHT // 2],
    }
    return temp_values, stats


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze Tiny1-C temperature raw frame.")
    parser.add_argument("--raw", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\binary_capture\binary_temp.raw"))
    parser.add_argument("--out", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\temp_analysis"))
    parser.add_argument("--csv", action="store_true", help="Also export per-pixel CSV.")
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    raw_values = read_temp_raw(args.raw)
    temp_values, stats = analyze(raw_values)
    valid_temps = [v for v in temp_values if not math.isnan(v)]
    low = percentile(valid_temps, 1)
    high = percentile(valid_temps, 99)

    gray_pixels = []
    color_pixels = []
    for temp in temp_values:
        if math.isnan(temp):
            level = 0
        else:
            level = normalize(temp, low, high)
        gray_pixels.append(level)
        color_pixels.append(iron_color(level))

    write_bmp_gray8(args.out / "temperature_gray_celsius.bmp", gray_pixels)
    write_bmp_rgb24(args.out / "temperature_iron_celsius.bmp", color_pixels)

    stats_path = args.out / "temperature_stats.json"
    stats_path.write_text(json.dumps(stats, indent=2, ensure_ascii=False), encoding="utf-8")

    summary_lines = [
        "Tiny1-C temperature analysis",
        f"raw: {args.raw}",
        f"formula: {stats['unit_assumption']}",
        f"valid pixels: {stats['valid_pixels']} / {stats['pixels']}",
        f"min: {stats['min_c']:.2f} C at {stats['min_xy']}",
        f"max: {stats['max_c']:.2f} C at {stats['max_xy']}",
        f"mean/median: {stats['mean_c']:.2f} C / {stats['median_c']:.2f} C",
        f"p01/p99 display range: {stats['p01_c']:.2f} C / {stats['p99_c']:.2f} C",
        f"center: {stats['center_c']:.2f} C at {stats['center_xy']}" if stats["center_c"] is not None else "center: invalid",
    ]
    (args.out / "temperature_summary.txt").write_text("\n".join(summary_lines) + "\n", encoding="utf-8")

    if args.csv:
        write_csv(args.out / "temperature_pixels.csv", raw_values, temp_values)

    print("\n".join(summary_lines))
    print(f"Wrote {args.out / 'temperature_gray_celsius.bmp'}")
    print(f"Wrote {args.out / 'temperature_iron_celsius.bmp'}")
    print(f"Wrote {stats_path}")


if __name__ == "__main__":
    main()
