"""
Talks to the Arduino running arduino/server/server.ino (used by main.py).

Hoop position: the hoop STARTS IN THE TOP-LEFT CORNER = (0, 0).
Position (x, y) = steps RIGHT and DOWN from that corner. The Arduino doesn't
report it (printing could make the motors stall), so we count it here:
every small move we send is added up. Stepper motors make exactly the steps
they're told to, as long as they don't stall.

Protocol, 115200 baud, one line per message:
    to Arduino:   "wd"       held keys
                  "m30,-20"  small move: 30 steps right, 20 steps up
    from Arduino: "RESET"    once when it starts (position back to 0, 0)
"""

import sys
import time

import serial
from serial.tools import list_ports

BAUD = 115200
HINTS = ("usbmodem", "usbserial", "usb serial", "arduino", "ch340", "wchusb", "ttyacm", "ttyusb")
ARDUINO_VENDOR_IDS = (0x2341, 0x2A03, 0x1A86)  # Arduino, Arduino.org, CH340 clones


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    for p in list_ports.comports():
        info = f"{p.device} {p.description}".lower()
        if p.vid in ARDUINO_VENDOR_IDS or any(h in info for h in HINTS):
            return p.device
    return None


class Arduino:
    def __init__(self):
        self.serial = None
        self.position = None     # (x, y) steps right/down from the top-left start
        self.received = ""       # text received but not yet a full line

        port = find_port()
        if port is None:
            names = [p.device for p in list_ports.comports()]
            print(f"No Arduino found (ports seen: {names}): running without motors.\n"
                  f"Give the port to use it, e.g.  python {sys.argv[0]} COM5")
            return
        self.serial = serial.Serial(port, BAUD, timeout=0)
        print(f"Connected to {port}. Waiting for the Arduino to restart...")
        time.sleep(2)  # opening the port resets the Uno (so the position starts at 0, 0)
        self.serial.reset_input_buffer()
        self.position = (0, 0)

    @property
    def connected(self):
        return self.serial is not None

    def send_keys(self, keys):
        """Held keys, e.g. "wd" ("" = nothing held)."""
        self.send(keys)

    def nudge(self, dx, dy):
        """Small move: dx steps right (negative = left), dy steps down (negative = up)."""
        dx, dy = int(dx), int(dy)
        if (dx or dy) and self.serial is not None:
            self.send(f"m{dx},{dy}")
            self.position = (self.position[0] + dx, self.position[1] + dy)

    def send(self, line):
        if self.serial is not None:
            self.serial.write((line + "\n").encode())

    def update(self):
        """Read what the Arduino sent (call every loop): "RESET" zeroes the position."""
        if self.serial is None or not self.serial.in_waiting:
            return
        self.received += self.serial.read(self.serial.in_waiting).decode(errors="ignore")
        *lines, self.received = self.received.split("\n")
        for line in lines:
            line = line.strip()
            if line.endswith("RESET"):
                # Arduino restarted (RESET button): position is back to 0, 0
                self.position = (0, 0)
                print("Arduino reset: hoop position zeroed (0, 0 = top-left corner)")
            elif line:
                print("Arduino:", line)

    def position_text(self):
        if not self.connected:
            return "Hoop: no Arduino"
        x, y = self.position
        return f"Hoop: {x} steps right, {y} steps down (from top-left)"

    def close(self):
        if self.serial is not None:
            self.send("")  # release everything before closing
            self.serial.close()
