"""Build the ODESC images from bootloader.bin + ODrive's ODriveFirmware.bin (linked at 0x08008000).

    python make_images.py <bootloader.bin> <odrive.bin> <out dir>

Writes:
  odesc-app.bin   the ODrive image to send over CAN (padded with 0xFF to a multiple of 8)
  odesc-full.bin  bootloader + app record + ODrive, for the one-time USB install at 0x08000000
"""
import os
import struct
import sys

APP_OFFSET = 0x8000
RECORD_OFFSET = 0x4000
RECORD_MAGIC = 0x0DE5C0DE
SECTOR0 = 0x4000


def stm32_crc(data):
    crc = 0xFFFFFFFF
    for (w,) in struct.iter_unpack("<I", data):
        crc ^= w
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def pad8(data):
    return data + b"\xFF" * (-len(data) % 8)


def main(bl_path, app_path, out):
    bl = open(bl_path, "rb").read()
    if len(bl) > SECTOR0:
        sys.exit("bootloader is %d bytes, more than sector 0" % len(bl))
    app = pad8(open(app_path, "rb").read())
    crc = stm32_crc(app)
    record = struct.pack("<IIII", RECORD_MAGIC, len(app), crc, ~RECORD_MAGIC & 0xFFFFFFFF)
    full = bl + b"\xFF" * (RECORD_OFFSET - len(bl)) + record + b"\xFF" * (APP_OFFSET - RECORD_OFFSET - 16) + app
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "odesc-app.bin"), "wb").write(app)
    open(os.path.join(out, "odesc-full.bin"), "wb").write(full)
    print("bootloader %d bytes, app %d bytes, app crc %08X" % (len(bl), len(app), crc))


if __name__ == "__main__":
    main(*sys.argv[1:4])
