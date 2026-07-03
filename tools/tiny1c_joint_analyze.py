import argparse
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


def read_frame(path: Path) -> bytes:
    data = path.read_bytes()
    expected = PIXELS * 2
    if len(data) != expected:
        raise ValueError(f"expected {expected} bytes, got {len(data)}: {path}")
    return data


def temp_c(raw: int) -> float:
    return raw / TEMP_SCALE - KELVIN_OFFSET


def percentile(values: list[float], pct: float) -> float:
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


def iron_color(level: int) -> tuple[int, int, int]:
    x = level / 255.0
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


def write_bmp_rgb24(path: Path, pixels: list[tuple[int, int, int]], width: int, height: int) -> None:
    row_stride = (width * 3 + 3) & ~3
    pixel_data_size = row_stride * height
    header_size = 14 + 40
    padding = bytes(row_stride - width * 3)

    with path.open("wb") as f:
        f.write(b"BM")
        f.write(struct.pack("<IHHI", header_size + pixel_data_size, 0, 0, header_size))
        f.write(struct.pack("<IiiHHIIiiII", 40, width, height, 1, 24, 0,
                            pixel_data_size, 2835, 2835, 0, 0))
        for y in range(height - 1, -1, -1):
            start = y * width
            for r, g, b in pixels[start:start + width]:
                f.write(bytes((b, g, r)))
            f.write(padding)


def draw_cross(pixels: list[tuple[int, int, int]], x: int, y: int, color: tuple[int, int, int], radius: int = 8) -> None:
    for dx in range(-radius, radius + 1):
        set_pixel(pixels, x + dx, y, color)
    for dy in range(-radius, radius + 1):
        set_pixel(pixels, x, y + dy, color)
    for dx in range(-3, 4):
        set_pixel(pixels, x + dx, y - radius, color)
        set_pixel(pixels, x + dx, y + radius, color)
    for dy in range(-3, 4):
        set_pixel(pixels, x - radius, y + dy, color)
        set_pixel(pixels, x + radius, y + dy, color)


def set_pixel(pixels: list[tuple[int, int, int]], x: int, y: int, color: tuple[int, int, int]) -> None:
    if 0 <= x < WIDTH and 0 <= y < HEIGHT:
        pixels[y * WIDTH + x] = color


def make_image_pixels(image_data: bytes) -> list[tuple[int, int, int]]:
    y_values = list(image_data[0::2])
    return [(v, v, v) for v in y_values]


def make_temp_pixels(temp_values: list[float], low: float, high: float) -> list[tuple[int, int, int]]:
    pixels = []
    for value in temp_values:
        level = 0 if math.isnan(value) else normalize(value, low, high)
        pixels.append(iron_color(level))
    return pixels


def side_by_side(left: list[tuple[int, int, int]], right: list[tuple[int, int, int]]) -> tuple[list[tuple[int, int, int]], int, int]:
    gap = 8
    width = WIDTH * 2 + gap
    height = HEIGHT
    out = [(24, 24, 24)] * (width * height)
    for y in range(HEIGHT):
        for x in range(WIDTH):
            out[y * width + x] = left[y * WIDTH + x]
            out[y * width + WIDTH + gap + x] = right[y * WIDTH + x]
    return out, width, height


def main() -> None:
    parser = argparse.ArgumentParser(description="Overlay Tiny1-C temperature hotspots on image and temp frames.")
    parser.add_argument("--image", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\joint_capture\binary_image.raw"))
    parser.add_argument("--temp", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\joint_capture\binary_temp.raw"))
    parser.add_argument("--out", type=Path, default=Path(r"C:\Users\orange\Desktop\红外摄像头\结果\joint_analysis"))
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    image_data = read_frame(args.image)
    temp_data = read_frame(args.temp)
    raw_values = [temp_data[i] | (temp_data[i + 1] << 8) for i in range(0, len(temp_data), 2)]
    temp_values = [temp_c(v) if v else float("nan") for v in raw_values]
    valid = [(idx, temp_values[idx]) for idx, raw in enumerate(raw_values) if raw != 0]
    valid_temps = [v for _, v in valid]

    max_idx, max_c = max(valid, key=lambda item: item[1])
    min_idx, min_c = min(valid, key=lambda item: item[1])
    center_idx = (HEIGHT // 2) * WIDTH + WIDTH // 2
    center_c = temp_values[center_idx]
    p01 = percentile(valid_temps, 1)
    p99 = percentile(valid_temps, 99)

    max_xy = [max_idx % WIDTH, max_idx // WIDTH]
    min_xy = [min_idx % WIDTH, min_idx // WIDTH]
    center_xy = [WIDTH // 2, HEIGHT // 2]

    image_pixels = make_image_pixels(image_data)
    temp_pixels = make_temp_pixels(temp_values, p01, p99)

    for pixels in (image_pixels, temp_pixels):
        draw_cross(pixels, max_xy[0], max_xy[1], (255, 0, 0), 9)
        draw_cross(pixels, min_xy[0], min_xy[1], (0, 255, 255), 7)
        draw_cross(pixels, center_xy[0], center_xy[1], (0, 255, 0), 6)

    combined, combined_w, combined_h = side_by_side(image_pixels, temp_pixels)
    write_bmp_rgb24(args.out / "joint_image_hotspots.bmp", image_pixels, WIDTH, HEIGHT)
    write_bmp_rgb24(args.out / "joint_temp_hotspots.bmp", temp_pixels, WIDTH, HEIGHT)
    write_bmp_rgb24(args.out / "joint_side_by_side.bmp", combined, combined_w, combined_h)

    summary = {
        "image_raw": str(args.image),
        "temp_raw": str(args.temp),
        "formula": "temp_c = raw_u16 / 64 - 273.15",
        "marker_colors": {
            "max": "red",
            "min": "cyan",
            "center": "green",
        },
        "valid_pixels": len(valid_temps),
        "zero_pixels": PIXELS - len(valid_temps),
        "min_c": round(min_c, 4),
        "min_xy": min_xy,
        "max_c": round(max_c, 4),
        "max_xy": max_xy,
        "center_c": round(center_c, 4) if not math.isnan(center_c) else None,
        "center_xy": center_xy,
        "mean_c": round(statistics.fmean(valid_temps), 4),
        "median_c": round(statistics.median(valid_temps), 4),
        "display_p01_c": round(p01, 4),
        "display_p99_c": round(p99, 4),
    }
    (args.out / "joint_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    lines = [
        "Tiny1-C joint image/temp analysis",
        f"formula: {summary['formula']}",
        "markers: red=max, cyan=min, green=center",
        f"max: {summary['max_c']:.2f} C at {summary['max_xy']}",
        f"min: {summary['min_c']:.2f} C at {summary['min_xy']}",
        f"center: {summary['center_c']:.2f} C at {summary['center_xy']}" if summary["center_c"] is not None else "center: invalid",
        f"mean/median: {summary['mean_c']:.2f} C / {summary['median_c']:.2f} C",
    ]
    (args.out / "joint_summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"Wrote {args.out / 'joint_image_hotspots.bmp'}")
    print(f"Wrote {args.out / 'joint_temp_hotspots.bmp'}")
    print(f"Wrote {args.out / 'joint_side_by_side.bmp'}")


if __name__ == "__main__":
    main()
