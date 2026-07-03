import argparse
import re
import struct
from pathlib import Path


WIDTH = 256
HEIGHT = 192
FRAME_BYTES = WIDTH * HEIGHT * 2


def extract_hex_frame(text: str, allow_partial: bool = False) -> bytes:
    begin = text.find("BEGIN_TINY1C_FRAME")
    end = text.find("END_TINY1C_FRAME")

    if begin >= 0 and end > begin:
        payload = text[begin + len("BEGIN_TINY1C_FRAME"):end]
        hex_chars = []
        for ch in payload:
            if ch in "0123456789abcdefABCDEF":
                hex_chars.append(ch)
    elif allow_partial:
        if end >= 0:
            text = text[:end]
        chunks = re.findall(r"[0-9A-Fa-f]{16,}", text)
        hex_chars = list("".join(chunks))
    else:
        raise ValueError("Cannot find BEGIN_TINY1C_FRAME / END_TINY1C_FRAME markers.")

    if len(hex_chars) % 2 != 0:
        raise ValueError("Odd number of hex characters in frame dump.")

    data = bytes.fromhex("".join(hex_chars))
    if len(data) > FRAME_BYTES:
        data = data[:FRAME_BYTES]
    if len(data) != FRAME_BYTES and not allow_partial:
        raise ValueError(f"Expected {FRAME_BYTES} bytes, got {len(data)} bytes.")
    return data


def frame_to_u16(data: bytes) -> list[int]:
    return [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]


def scale_to_u8(values: list[int]) -> list[int]:
    nonzero = [v for v in values if v != 0]
    if not nonzero:
        return [0] * len(values)

    low = min(nonzero)
    high = max(nonzero)
    if high <= low:
        return [128 if v else 0 for v in values]

    return [0 if v == 0 else max(0, min(255, (v - low) * 255 // (high - low))) for v in values]


def write_bmp_gray8(path: Path, pixels: list[int]) -> None:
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


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert Tiny1-C UART HEX frame dump to RAW and BMP.")
    parser.add_argument("log", type=Path, help="Serial log text containing BEGIN_TINY1C_FRAME markers.")
    parser.add_argument("-o", "--output", type=Path, default=None, help="Output file prefix.")
    parser.add_argument("--partial", action="store_true", help="Allow incomplete logs without BEGIN marker.")
    args = parser.parse_args()

    text = args.log.read_text(encoding="utf-8", errors="ignore")
    data = extract_hex_frame(text, allow_partial=args.partial)
    padded_data = data + bytes(FRAME_BYTES - len(data))
    values = frame_to_u16(padded_data)
    pixels = scale_to_u8(values)

    prefix = args.output if args.output is not None else args.log.with_suffix("")
    raw_path = prefix.with_suffix(".raw")
    bmp_path = prefix.with_suffix(".bmp")

    raw_path.write_bytes(data)
    write_bmp_gray8(bmp_path, pixels)

    nonzero = [v for v in values if v != 0]
    print(f"Wrote {raw_path}")
    print(f"Wrote {bmp_path}")
    print(f"frame_bytes={len(data)} expected={FRAME_BYTES}")
    print(f"u16 pixels={len(values)} nonzero={len(nonzero)} min={min(nonzero) if nonzero else 0} max={max(nonzero) if nonzero else 0}")


if __name__ == "__main__":
    main()
