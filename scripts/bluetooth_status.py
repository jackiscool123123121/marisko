"""Read Marisko Bluetooth status and playback counters. Requires pyserial."""
import argparse
import os
import shutil
import struct
import subprocess
import sys
import time

STATES = ("off", "starting radio", "restoring pairing", "searching", "choose a track",
          "connecting", "preparing volume", "starting stream", "streaming", "failed")
ERRORS = ("none", "UART error", "no response from factory radio", "no receivers found",
          "selection timed out", "connection failed", "stream start failed",
          "connection lost", "I2S inactive or stalled", "unsupported radio software")

def read_reply(port, command, expected):
    # The only outbound requests are the two zero-payload status commands.
    if (command, expected) not in ((0x13, 120), (0x0f, 36)):
        raise ValueError("Unknown status request")
    port.write(struct.pack("<BI", command, 0))
    header = port.read(5)
    if len(header) != 5:
        raise OSError("Marisko did not reply. Check the cable and close other USB tools.")
    status, n = struct.unpack("<BI", header)
    if status or n != expected:
        raise ValueError("Unexpected status reply. Check that the Bluetooth build is installed.")
    data = port.read(n)
    if len(data) != n:
        raise OSError("Incomplete status reply")
    return data

def report(port):
    data = read_reply(port, 0x13, 120)
    if data[0] != 1 or data[1] >= len(STATES) or data[2] >= len(ERRORS) or data[3] > 4:
        raise ValueError("Unsupported Bluetooth status version or invalid response")
    audio = struct.unpack("<9I", read_reply(port, 0x0f, 36))
    state = STATES[data[1]]
    detail = [state]
    if data[2]:
        detail.append(ERRORS[data[2]])
    if data[4]:
        detail.append("pairing pending save" if data[5] else "pairing saved")
    if not data[6]:
        detail.append("temporary pairing only")
    frames, bad, event = struct.unpack_from("<IIH", data, 8)
    detail.extend((f"radio events {frames}", f"malformed {bad}", f"last 0x{event:04x}",
                   f"recoveries {audio[0]}", f"write failures {audio[1]}",
                   f"read {audio[3]} us", f"audio blocks {audio[5]}", f"CRC errors {audio[6]}"))
    if data[1] == 4:
        for i in range(data[3]):
            raw = data[24+i*24:48+i*24].split(b"\0", 1)[0]
            name = "".join(chr(c) if 32 <= c <= 126 else "?" for c in raw)
            detail.append(f"T{i+1} {name or 'unnamed receiver'}")
    return " | ".join(detail)

def main():
    import serial
    from serial.tools import list_ports
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-c", "--count", type=int, default=1, help="number of one-second samples")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("count must be positive")
    devices = [p.device for p in list_ports.comports() if (p.vid,p.pid) == (0x2fe3,0x0101)
               and (p.manufacturer or "").lower() == "marisko"]
    if len(devices) != 1:
        raise OSError("Expected one USB-connected Marisko player.")
    device = devices[0]
    if os.name == "posix" and shutil.which("lsof"):
        paths = {device, device.replace("/dev/cu.", "/dev/tty.")}
        if subprocess.run(["lsof", "-t", *paths], capture_output=True).stdout:
            raise OSError("Another app is using the player. Leave any transfer running until it finishes.")
    options = {"exclusive": True} if os.name == "posix" else {}
    with serial.Serial(device, 115200, timeout=2, write_timeout=1, **options) as port:
        for i in range(args.count):
            if i:
                time.sleep(1)
            print(report(port), flush=True)

if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, ImportError) as error:
        sys.exit(str(error))
