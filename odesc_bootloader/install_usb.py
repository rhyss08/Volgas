"""One-time install over the ODESC's USB: bootloader + app record + ODrive (build/odesc-full.bin).

Gets the ODESC into the STM32 USB bootloader (from ODrive or FFBeast; with BOOT0 held it's there
already), full erase, write at 0x08000000. The erase wipes ODrive's settings: run
wheelbase_firmware/odrive-0.5.6-uartfix/restore_settings.py and setup_can.py afterwards.
Needs the ODESC's USB and Volgas closed.
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, r"C:\Projects\Simulator project\pc_app")

PROG = r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
IMAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "build", "odesc-full.bin")


def run(args, timeout=180):
    p = subprocess.run([PROG] + args, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def bootloader_up():
    return "USB1" in run(["-l", "usb"], 30)[1]


if not bootloader_up():
    print("putting the ODESC into update mode...", flush=True)
    import volgas_ffbeast_api as fb
    wb = fb.FFBeastWheel()
    if wb.connect():
        wb.switch_to_dfu()
        try:
            wb.close()
        except Exception:
            pass
    else:
        import odrive
        try:
            odrive.find_any(timeout=15).enter_dfu_mode()
        except Exception as ex:
            print("  (expected disconnect: %s)" % type(ex).__name__, flush=True)
    for _ in range(40):
        time.sleep(0.5)
        if bootloader_up():
            break
    else:
        sys.exit("The ODESC did not appear in update mode.")

print("in the USB bootloader; erasing and writing bootloader + ODrive...", flush=True)
code, out = run(["-c", "port=USB1", "-e", "all", "-w", IMAGE, "0x08000000", "-v", "-s", "0x08000000"], 300)
print(out[-500:], flush=True)
if code != 0 or "verified successfully" not in out.lower():
    sys.exit("FLASH FAILED (the board stays in update mode; run this again).")
print("INSTALLED - now run restore_settings.py, then setup_can.py", flush=True)
