# STM32N6 Tiny1-C Infrared Camera

This repository collects the working STM32N6 + Tiny1-C infrared camera debug code.

It contains:

- High-frame-rate SPI3 frame reading for Tiny1-C image and temperature frames.
- External Flash capture/readback for both image and temperature frames.
- A separated Tiny1-C driver module so camera initialization and frame protocol are not buried in `main.c`.
- PC-side Python tools for serial capture, live preview, and image/temperature post-processing.

## Repository Layout

```text
firmware/INFRARED/                         STM32CubeIDE project
firmware/INFRARED/FSBL/Core/Src/main.c     Thin app loop: peripherals, LED tick, UART commands
firmware/INFRARED/FSBL/Core/Src/tiny1c_debug_driver.c
firmware/INFRARED/FSBL/Core/Inc/tiny1c_debug_driver.h
firmware/INFRARED/FSBL/Core/Src/tiny1c_port_stm32_hal.c
firmware/INFRARED/FSBL/Core/Inc/tiny1c_port_stm32_hal.h
tools/                                     PC serial capture and image tools
docs/                                      Protocol and porting notes
reference/                                Previous working monolithic main.c versions
```

The Tiny1-C protocol code is split as:

- `tiny1c_debug_driver.c/h`: camera probe, preview start, 25 fps switch command, image/temp SPI frame reads, binary dump, Flash frame header/CRC/slots.
- `tiny1c_port_stm32_hal.c/h`: STM32 HAL bindings for I2C2, SPI3, USART3, GPIO CS/VSYNC, and EXTMEM/XSPI2 Flash.
- `main.c`: initializes CubeMX peripherals, blinks LED, receives UART commands, and calls `Tiny1C_STM32_ProcessCommand()`.

## Hardware Assumptions

- MCU: STM32N6 custom board.
- Camera: Tiny1-C Mini256 AC010, 256 x 192 effective pixels.
- I2C: I2C2, Tiny1-C address `0x3C << 1`, ID registers `0x0000/0x0001 = 0x53/0x52`.
- SPI: SPI3, software CS on `PD7`, CPOL high, CPHA 2 edge, prescaler 2.
- VSYNC sample pin: `PH7`.
- Debug UART: USART3, `1500000 8N1`.
- External Flash: XSPI2 through STM32 EXTMEM manager.

## UART Commands

```text
i / I    Tiny1-C I2C probe and ID read
v / V    Sample PH7 VSYNC for 1000 ms
s / S    Read one image frame to RAM, default direct-trim path
t / T    Read one temperature frame to RAM, default direct-trim path
d / D    Dump current RAM frame as HEX text
b / B    Dump current RAM frame as binary packet
h        Baseline image FPS test
j        Baseline temperature FPS test
k        Direct-trim image FPS test
l        Direct-trim temperature FPS test
f / F    Initialize/check external Flash
w        Write current RAM frame to the matching Flash slot
a        Capture image + temperature frames and write both to Flash
r        Read current frame type back from Flash
R        Read image + temperature frames back from Flash
p        Dump current Flash readback frame as binary packet
P        Read back and dump both Flash frames as binary packets
```

## Frame Protocol

Tiny1-C preview initialization:

```text
stop preview:   write 0x1D00 = 0F 02 00 00 00 00 00 00
25 fps switch:  write 0x1D00 = 0F 08 01 00 00 00 00 00
start step 0:   write 0x9D00 = 0F C1 00 00 00 00 00 08
start step 1:   write 0x1D08 = 00 00 01 00 01 80 19 08
```

SPI frame read:

```text
image first packet command: 0xAA
temp first packet command:  0xCC
continue packet command:    0x55
chunk length:               4096 bytes
first packet skip:          512 bytes
continue packet skip:       1 byte
frame size:                 256 * 192 * 2 = 98304 bytes
```

The direct-trim path avoids reading unused bytes in the last chunk and receives continuation chunks directly into the frame buffer. The measured result from the archived v17 test was about `9.60 FPS` for image and temperature reads over SPI3.

## Flash Layout

Each Flash slot stores:

```text
256-byte header + 98304-byte raw frame
```

Slot addresses:

```text
image slot: 0x00300000
temp slot:  0x00320000
```

Header fields:

```text
offset 0   uint32 magic   0x46433154 ("T1CF")
offset 4   uint32 version 1
offset 8   uint32 width   256
offset 12  uint32 height  192
offset 16  uint32 bytes   98304
offset 20  uint32 crc32   reflected CRC32 of raw frame
offset 24  uint8  command 0xAA image or 0xCC temp
```

## PC Tools

Typical Flash capture/readback:

```powershell
python tools/capture_flash_image_temp_com13.py --port COM13 --baud 1500000 --out output
```

Live preview:

```powershell
python tools/tiny1c_live_preview_com13.py --port COM13 --baud 1500000 --out output
```

Data interpretation:

- Image frame is little-endian `uint16`; the low byte can be used as an 8-bit grayscale preview.
- Temperature frame is little-endian `uint16`; approximate Celsius is `raw / 64.0 - 273.15`, with `0` treated as invalid.

## Notes

- The STM32CubeIDE project is under `firmware/INFRARED`.
- Open/import the project in STM32CubeIDE, build the `FSBL` target, and flash according to your board boot-pin setup.
- Generated ST files keep their original ST license headers. The Tiny1-C driver extraction and helper scripts are provided for this debug project.

