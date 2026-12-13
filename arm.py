#!/usr/bin/env python3
"""
arm.py - move the Adeept 5-DOF robotic arm (ADA031) from Python over USB.

The easy way, on Windows: double-click START.bat. It runs "py arm.py start", which finds
the arm, puts the firmware on its board the first time, and shows a menu.

By hand (on Mac/Linux type python3 instead of py):

    py arm.py flash      put the control firmware on the arm's board (once)
    py arm.py check      connect and report what it sees, nothing moves
    py arm.py demo       small test moves
    py arm.py mouse      drive it with the mouse
    py arm.py jog        drive it from the keyboard

In your own script:

    from arm import Arm

    with Arm() as arm:
        arm.home()
        arm.move(base=120, shoulder=70, seconds=1.5)
        arm.grip("close")
        print(arm.pose())

Angles are servo degrees, 0-180, and 90 is the straight-up pose the arm was built in.
Joints, in order: base, shoulder, elbow, wrist, gripper.
Add --sim to any command to try it without the arm.
"""

from __future__ import annotations

import argparse
import base64
import collections
import json
import logging
import math
import os
import sys
import time
import zlib

__version__ = "1.0"

FIRMWARE_VERSION = 1
BAUD = 115200
JOINTS = ("base", "shoulder", "elbow", "wrist", "gripper")
NJ = len(JOINTS)

HERE = os.path.dirname(os.path.abspath(__file__))
STATE_FILE = os.path.join(HERE, "arm_state.json")
WAYPOINT_FILE = os.path.join(HERE, "waypoints.json")

log = logging.getLogger("arm")

# The two boards Adeept has shipped with this arm. Pins and gripper range come from
# Adeept's own sketches for each board; a bigger gripper angle is more open on both.
BOARDS = {
    "micro": {
        "label": "Adeept Arm Drive Board V3.0 (micro-USB socket)",
        "pins": (9, 6, 5, 3, 11),
        "limits": ((0, 180), (0, 180), (0, 180), (0, 180), (35, 90)),
        "home": (90, 90, 90, 90, 90),
        "grip_open": 90,
        "grip_closed": 35,
        "battery": False,
    },
    "usbc": {
        "label": "Adeept Robotic Arm Control Board V4.0 (USB-C socket)",
        "pins": (10, 9, 8, 7, 6),
        "limits": ((0, 180), (0, 180), (0, 180), (0, 180), (80, 180)),
        "home": (90, 90, 90, 90, 90),
        "grip_open": 170,
        "grip_closed": 80,
        "battery": True,
    },
}
BOARD_ALIASES = {
    "micro": "micro", "microusb": "micro", "micro-usb": "micro", "v3": "micro", "old": "micro",
    "usbc": "usbc", "usb-c": "usbc", "c": "usbc", "v4": "usbc", "new": "usbc",
}

# USB-serial chips: the micro-USB board has a CH340, the USB-C board a CH343.
WCH_VID = 0x1A86
PID_TO_BOARD = {0x7523: "micro", 0x7522: "micro", 0x5523: "micro",
                0x55D3: "usbc", 0x55D4: "usbc", 0x55D2: "usbc"}

PYSERIAL_HINT = ("This needs the pyserial package. It normally comes in the _vendor folder next to\n"
                 "arm.py; if that folder got left behind, install it with:  py -m pip install pyserial")


class ArmError(Exception):
    """A problem the person at the keyboard can do something about."""


class NoFirmware(ArmError):
    """The board is there but is not running the arm firmware."""


def _pyserial():
    """The pyserial module: the copy shipped in _vendor next to this file, else an installed one."""
    vendor = os.path.join(HERE, "_vendor")
    if os.path.isdir(os.path.join(vendor, "serial")) and vendor not in sys.path:
        sys.path.insert(0, vendor)
    try:
        import serial
        import serial.tools.list_ports
    except ImportError:
        raise ArmError(PYSERIAL_HINT)
    if not hasattr(serial, "Serial"):
        raise ArmError("A different package called 'serial' is installed in place of pyserial.\n"
                       "Fix it with:  py -m pip uninstall serial   then   py -m pip install pyserial")
    return serial


# ----------------------------------------------------------------------------- ports

class PortInfo:
    def __init__(self, device, description="", vid=None, pid=None, board=None):
        self.device = device
        self.description = description
        self.vid = vid
        self.pid = pid
        self.board = board          # "micro", "usbc" or None when the chip is not recognised

    @property
    def likely_arm(self):
        return self.board is not None or self.vid == WCH_VID


def _board_from_usb(vid, pid, text):
    if vid == WCH_VID and pid in PID_TO_BOARD:
        return PID_TO_BOARD[pid]
    text = (text or "").upper()
    if "CH343" in text or "CH9102" in text:
        return "usbc"
    if "CH340" in text or "CH341" in text:
        return "micro"
    return None


def list_ports():
    """Every serial port on this computer, as PortInfo objects."""
    found = []
    for p in _pyserial().tools.list_ports.comports():
        text = " ".join(str(x) for x in (p.description, p.manufacturer, p.hwid) if x)
        found.append(PortInfo(p.device, p.description or "", p.vid, p.pid,
                              _board_from_usb(p.vid, p.pid, text)))
    return found


def find_port(port=None):
    """Pick the arm's serial port. Returns (device, PortInfo or None)."""
    ports = list_ports()
    if port:
        for p in ports:
            if p.device.lower() == port.lower():
                return p.device, p
        return port, None
    likely = [p for p in ports if p.likely_arm]
    if len(likely) == 1:
        return likely[0].device, likely[0]
    if not likely:
        problem = driver_problem()
        if problem is not None:
            raise NoDriver(problem)
        seen = ", ".join(p.device for p in ports) or "none"
        raise ArmError(
            "Could not find the arm's USB port (serial ports seen: %s).\n"
            "  - Plug the board in with a USB cable that carries data, not a charge-only one.\n"
            "  - If Windows shows it in Device Manager as USB2.0-Serial with no COM port, the\n"
            "    driver is missing:  py arm.py driver\n"
            "  - If you know the port, pass it:  py arm.py --port COM5 check" % seen)
    names = ", ".join("%s (%s)" % (p.device, p.description) for p in likely)
    raise ArmError("More than one port could be the arm: %s.\nPick one with --port." % names)


# ----------------------------------------------------------------------------- Windows USB driver

# The micro-USB board's CH340 chip needs a driver that a fresh Windows does not have. Windows
# normally fetches it by itself, but not when it is offline or on a metered connection: then the
# board sits in Device Manager as "USB2.0-Serial" with no COM port. This part installs the chip
# maker's driver (signed by Microsoft) so nobody has to do that by hand.
DRIVER_ZIP_URL = "https://www.wch-ic.com/download/file?id=5"        # CH341SER.ZIP at the chip maker
DRIVER_ZIP_PAGE = "https://www.wch-ic.com/downloads/CH341SER_ZIP.html"
DRIVER_EXE_PAGE = "https://www.wch-ic.com/downloads/CH341SER_EXE.html"
DRIVER_PIDS = ("7523", "7522", "5523")                               # the chips that driver covers
DRIVER_DIR = os.path.join(HERE, "driver")                            # or unzip CH341SER.ZIP in here
DRIVER_BY_HAND = ("To do it by hand: get CH341SER.EXE from\n%s\nrun it and click INSTALL."
                  % DRIVER_EXE_PAGE)

# Runs as administrator, next to the driver's .INF. pnputil lives in the 64-bit System32 only,
# which a 32-bit program reaches as Sysnative.
DRIVER_SCRIPT = "\r\n".join((
    "@echo off",
    'set "PN=%windir%\\Sysnative\\pnputil.exe"',
    'if not exist "%PN%" set "PN=%windir%\\System32\\pnputil.exe"',
    '"%PN%" /add-driver "%~dp0{inf}" /install > "%~dp0install-driver.log" 2>&1',
    'set "CODE=%errorlevel%"',
    '"%PN%" /scan-devices >> "%~dp0install-driver.log" 2>&1',
    '>> "%~dp0install-driver.log" echo EXITCODE=%CODE%',
    "exit /b %CODE%",
    ""))
PNPUTIL_FINE = (0, 259, 3010)          # done / nothing left to do / done, restart wanted


def _on_windows():
    return os.name == "nt"


def _powershell(script, timeout=60):
    """Run a PowerShell script and return what it printed ('' if it could not run)."""
    import subprocess
    packed = base64.b64encode(script.encode("utf-16-le")).decode("ascii")
    try:
        done = subprocess.run(
            ["powershell", "-NoProfile", "-NonInteractive", "-EncodedCommand", packed],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return ""
    return done.stdout.decode("utf-8", "replace")


def windows_usb_chips():
    """On Windows: (problem code, device id, name) for each plugged-in WCH USB chip. 0 = working."""
    if not _on_windows():
        return []
    out = _powershell(
        "$ProgressPreference='SilentlyContinue'; "
        "Get-CimInstance Win32_PnPEntity | Where-Object { $_.PNPDeviceID -like 'USB\\VID_1A86*' } | "
        "ForEach-Object { [string]$_.ConfigManagerErrorCode + '|' + $_.PNPDeviceID + '|' + $_.Name }")
    chips = []
    for line in out.splitlines():
        parts = line.strip().split("|", 2)
        if len(parts) == 3 and parts[0].strip().isdigit():
            chips.append((int(parts[0]), parts[1].strip(), parts[2].strip()))
    return chips


def driver_problem():
    """On Windows: (usb product id, name, problem code) of an arm chip with no working driver."""
    for code, device, name in windows_usb_chips():
        up = device.upper()
        at = up.find("PID_")
        if code != 0 and at >= 0:
            return up[at + 4:at + 8], name, code
    return None


class NoDriver(ArmError):
    """Windows sees the arm's USB chip but has no working driver for it."""

    def __init__(self, problem):
        self.pid, self.name, self.code = problem
        self.fixable = self.pid in DRIVER_PIDS
        shown = self.name or "USB2.0-Serial"
        if self.fixable:
            text = ("Windows can see the arm's USB chip (it shows as \"%s\") but has no driver for it,\n"
                    "so there is no port to talk to.\n"
                    "  - Fix it with:  py arm.py driver   (START.bat offers it by itself)\n"
                    "  - %s" % (shown, DRIVER_BY_HAND.replace("\n", " ")))
        else:
            text = ("Windows can see the arm's USB chip (it shows as \"%s\") but it is not working\n"
                    "(Device Manager problem code %d).\n"
                    "  - Unplug the USB cable, plug it back in, and try again.\n"
                    "  - If it stays that way, install the chip maker's driver for it from wch-ic.com\n"
                    "    (CH343SER for the USB-C board)." % (shown, self.code))
        ArmError.__init__(self, text)


def _local_driver_inf():
    """The CH341SER.INF of a driver someone unzipped into the driver folder, or None."""
    best = None
    for folder, _dirs, files in os.walk(DRIVER_DIR):
        for name in files:
            if name.upper() == "CH341SER.INF":
                if "WIN 1X" in folder.upper():
                    return os.path.join(folder, name)
                best = best or os.path.join(folder, name)
    return best


def _fetch(url):
    """The bytes at `url` (at most 16 MB)."""
    import urllib.request
    try:
        request = urllib.request.Request(url, headers={"User-Agent": "arm.py"})
        with urllib.request.urlopen(request, timeout=60) as reply:
            return reply.read(16 * 1024 * 1024)
    except Exception as first:
        if not _on_windows():
            raise
        # Python cannot always check a site's certificate on Windows; Windows' own curl can.
        import subprocess
        import tempfile
        handle, path = tempfile.mkstemp(suffix=".zip")
        os.close(handle)
        try:
            done = subprocess.run(
                ["curl.exe", "-s", "-L", "-m", "90", "-A", "arm.py", "-o", path, url],
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=120)
            if done.returncode != 0:
                raise first
            with open(path, "rb") as f:
                return f.read()
        except (OSError, subprocess.SubprocessError):
            raise first
        finally:
            try:
                os.remove(path)
            except OSError:
                pass


def _download_driver(say=print):
    """Fetch the CH340 driver from the chip maker and unpack it. Returns the path of its .INF."""
    import io
    import tempfile
    import zipfile
    manual = ("%s\nOr, with no internet on this PC: get CH341SER.ZIP from\n%s\non any computer and "
              "unzip it into a folder called \"driver\" next to arm.py."
              % (DRIVER_BY_HAND, DRIVER_ZIP_PAGE))
    say("Downloading the driver from the chip maker (wch-ic.com, under 1 MB) ...")
    try:
        archive = zipfile.ZipFile(io.BytesIO(_fetch(DRIVER_ZIP_URL)))
        names = archive.namelist()
    except Exception as e:                       # offline, a proxy in the way, the site changed
        raise ArmError("Could not download the driver (%s).\n%s" % (e, manual))
    infs = [n for n in names if n.upper().split("/")[-1] == "CH341SER.INF"]
    infs.sort(key=lambda n: "WIN 1X" not in n.upper())          # the Windows 10/11 set first
    if not infs:
        raise ArmError("The download did not have the driver in it.\n" + manual)
    folder = infs[0].rsplit("/", 1)[0] + "/" if "/" in infs[0] else ""
    out = tempfile.mkdtemp(prefix="arm-driver-")
    for n in names:
        rest = n[len(folder):] if n.startswith(folder) else ""
        if rest and "/" not in rest and "\\" not in rest and not rest.startswith("."):
            with open(os.path.join(out, rest), "wb") as f:
                f.write(archive.read(n))
    inf = os.path.join(out, infs[0].split("/")[-1])
    with open(inf, "rb") as f:
        covers = b"VID_1A86&PID_7523" in f.read().upper()
    if not covers or not any(n.upper().endswith(".CAT") for n in os.listdir(out)):
        raise ArmError("The downloaded driver does not look right.\n" + manual)
    return inf


def install_driver(say=print):
    """Install the CH340 driver. Windows asks for permission. Returns when the arm's port is there."""
    import re
    import shutil
    inf = _local_driver_inf()
    downloaded = inf is None
    if downloaded:
        inf = _download_driver(say)
    folder = os.path.dirname(inf)
    script = os.path.join(folder, "install-driver.cmd")
    log = os.path.join(folder, "install-driver.log")
    try:
        if os.path.exists(log):
            os.remove(log)
        with open(script, "w", encoding="ascii", newline="") as f:
            f.write(DRIVER_SCRIPT.replace("{inf}", os.path.basename(inf)))
        say("Installing it. Windows asks for permission now: choose Yes.")
        out = _powershell(
            "$ProgressPreference='SilentlyContinue'; "
            "try { $p = Start-Process -FilePath '%s' -Verb RunAs -Wait -PassThru -WindowStyle Hidden "
            "-ErrorAction Stop; "
            "'EXIT|' + $p.ExitCode } catch { 'FAILED|' + $_.Exception.Message }"
            % script.replace("'", "''"), timeout=300)
        report = ""
        try:
            with open(log, "rb") as f:
                raw = f.read()
            try:
                report = raw.decode("oem", "replace")
            except LookupError:
                report = raw.decode("latin-1")
        except OSError:
            pass
        found = re.search(r"EXITCODE=(-?\d+)", report)
        if not found:                            # the script never ran
            words = [l for l in out.strip().splitlines() if l.startswith("FAILED|")]
            why = words[-1].split("|", 1)[1].strip() if words else "no answer from Windows"
            raise ArmError("The driver was not installed: Windows did not run the installer (%s).\n"
                           "Try again and choose Yes when Windows asks for permission.\n%s"
                           % (why, DRIVER_BY_HAND))
        code = int(found.group(1))
        if code not in PNPUTIL_FINE:
            said = [l.strip() for l in report.splitlines()
                    if l.strip() and not l.startswith("EXITCODE=")]
            raise ArmError("Windows did not take the driver (pnputil code %d).\n%s\n%s"
                           % (code, "\n".join("  " + l for l in said[-6:]), DRIVER_BY_HAND))
    finally:
        if downloaded:
            shutil.rmtree(folder, ignore_errors=True)
    say("Waiting for Windows to set the arm's port up ...")
    deadline = time.monotonic() + 30.0
    while not any(p.likely_arm for p in list_ports()):
        if time.monotonic() > deadline:
            raise ArmError("The driver is in Windows now, but the arm's port has not appeared yet.\n"
                           "Unplug the arm's USB cable, plug it back in, and try again.")
        time.sleep(1.0)


# ----------------------------------------------------------------------------- links

class SerialLink:
    """Line-based talk with the board over a real serial port."""

    def __init__(self, port):
        serial = self._serial = _pyserial()
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = BAUD
        ser.timeout = 0.05
        ser.write_timeout = 2
        # Keep DTR/RTS released so that opening the port does not reboot the board.
        # (Windows honours this; Mac and Linux reboot it anyway, which connect() allows for.)
        ser.dtr = False
        ser.rts = False
        try:
            ser.open()
        except serial.SerialException as e:
            raise ArmError(
                "Could not open %s: %s\n"
                "If another program has the port open (Arduino IDE Serial Monitor, another\n"
                "arm.py), close it and try again." % (port, e))
        self.ser = ser
        self._buf = b""

    def write(self, line):
        try:
            self.ser.write(line.encode("ascii") + b"\n")
        except self._serial.SerialException as e:
            raise ArmError("Lost the USB connection to the arm (%s)." % e)

    def readline(self, timeout):
        """One reply line without its line ending, or None if nothing came in time."""
        deadline = time.monotonic() + timeout
        last_look = False
        while True:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                raw, self._buf = self._buf[:nl], self._buf[nl + 1:]
                return raw.decode("ascii", "replace").strip()
            if last_look:
                return None
            if len(self._buf) > 4096:            # noise with no line ends: do not hoard it
                self._buf = self._buf[-256:]
            last_look = time.monotonic() >= deadline
            try:
                waiting = self.ser.in_waiting
                if waiting or not last_look:     # out of time: take only what is already here
                    self._buf += self.ser.read(waiting or 1)
            except (self._serial.SerialException, OSError) as e:
                raise ArmError("Lost the USB connection to the arm (%s)." % e)

    def pulse_reset(self):
        """Reboot the board the way the Arduino IDE does (a pulse on DTR/RTS)."""
        try:
            self.ser.dtr = False
            self.ser.rts = False
            time.sleep(0.25)
            self.ser.dtr = True
            self.ser.rts = True
            time.sleep(0.05)
            self.ser.dtr = False
            self.ser.rts = False
        except (self._serial.SerialException, OSError):
            pass
        self._buf = b""

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class SimLink:
    """A pretend arm that answers exactly like the firmware, for trying things without hardware."""

    def __init__(self):
        self.pins = [0] * NJ
        self.pins_set = False
        self.attached = False
        self.lo = [0.0] * NJ
        self.hi = [180.0] * NJ
        self.cur = [90.0] * NJ
        self.frm = [90.0] * NJ
        self.to = [90.0] * NJ
        self.moving = False
        self.ease = True
        self.t0 = 0.0
        self.dur = 0.0
        self.cap = 240.0
        self.dflt = 60.0
        self.knobs = [512] * NJ
        self._out = collections.deque(["READY ARMPY %d" % FIRMWARE_VERSION])

    # -- plumbing
    def write(self, line):
        for part in line.replace("\r", "\n").split("\n"):
            if len(part) >= 72:
                self._out.append("ERR line too long")
            elif part.strip(" ,\t"):
                self._out.append(self._handle(part))

    def readline(self, timeout):
        if self._out:
            return self._out.popleft()
        time.sleep(min(timeout, 0.02))
        return None

    def pulse_reset(self):
        self.__init__()

    def close(self):
        pass

    # -- behaviour, mirrors firmware/arm_firmware/arm_firmware.ino
    def _advance(self):
        if not self.moving:
            return
        elapsed = (time.monotonic() - self.t0) * 1000.0
        if elapsed >= self.dur:
            self.cur = list(self.to)
            self.moving = False
            return
        u = elapsed / self.dur
        if self.ease:
            u = u * u * (3.0 - 2.0 * u)
        self.cur = [f + (t - f) * u for f, t in zip(self.frm, self.to)]

    @staticmethod
    def _num(s):
        try:
            v = float(s)
        except ValueError:
            return None
        if not (-100000.0 < v < 100000.0):
            return None
        return v

    @staticmethod
    def _pose(a):
        return " ".join("%.1f" % x for x in a)

    def _handle(self, text):
        self._advance()
        argv = text.replace(",", " ").split()
        if len(argv) > 8:
            return "ERR too many values"
        c = argv[0].upper()
        argc = len(argv)
        if c == "ID":
            return "OK ID ARMPY %d" % FIRMWARE_VERSION
        if c == "Q":
            return "OK Q %d %d %s" % (self.attached, self.moving, self._pose(self.cur))
        if c in ("MOVE", "LINE"):
            if not self.attached:
                return "ERR not attached"
            if argc not in (NJ + 1, NJ + 2):
                return "ERR needs 5 angles and optional ms"
            target = []
            for i in range(NJ):
                if argv[i + 1] == "-":
                    target.append(self.to[i])
                    continue
                v = self._num(argv[i + 1])
                if v is None:
                    return "ERR bad number"
                target.append(min(max(v, self.lo[i]), self.hi[i]))
            ms = -1
            if argc == NJ + 2:
                v = self._num(argv[NJ + 1])
                if v is None or v < 0 or v > 600000:
                    return "ERR bad time"
                ms = int(v)
            ease = c == "MOVE"
            self.frm = list(self.cur)
            self.to = target
            delta = max(abs(t - f) for t, f in zip(self.to, self.frm))
            peak = 1.5 if ease else 1.0
            min_dur = int(delta * peak * 1000.0 / self.cap + 0.5)
            dur = int(delta * 1000.0 / self.dflt + 0.5) if ms < 0 else ms
            dur = max(dur, min_dur)
            self.ease, self.dur, self.t0 = ease, float(dur), time.monotonic()
            if dur == 0:
                self.cur = list(self.to)
                self.moving = False
            else:
                self.moving = True
            return "OK %s %d %s" % (c, dur, self._pose(self.to))
        if c == "STOP":
            self.to = list(self.cur)
            self.moving = False
            return "OK STOP " + self._pose(self.cur)
        if c == "PINS":
            if argc == NJ + 1:
                if self.attached:
                    return "ERR detach first"
                pins = []
                for a in argv[1:]:
                    v = self._num(a)
                    if v is None or v != int(v) or int(v) not in (3, 5, 6, 7, 8, 9, 10, 11):
                        return "ERR pin not allowed"
                    if int(v) in pins:
                        return "ERR pin used twice"
                    pins.append(int(v))
                self.pins, self.pins_set = pins, True
            elif argc != 1:
                return "ERR PINS needs 5 pins"
            return "OK PINS " + " ".join(str(p) for p in self.pins)
        if c == "LIM":
            if argc == 1:
                return "OK LIM " + " ".join("%.1f %.1f" % (a, b) for a, b in zip(self.lo, self.hi))
            vals = [self._num(a) for a in argv[1:]]
            if argc != 4 or None in vals:
                return "ERR LIM needs joint lo hi"
            j, lo, hi = vals
            if j != int(j) or j < 1 or j > NJ:
                return "ERR joint is 1-5"
            if lo < 0 or hi > 180 or lo >= hi:
                return "ERR need 0 <= lo < hi <= 180"
            self.lo[int(j) - 1], self.hi[int(j) - 1] = lo, hi
            return "OK LIM %d %.1f %.1f" % (j, lo, hi)
        if c == "ATT":
            if not self.pins_set:
                return "ERR send PINS first"
            if self.attached:
                return "ERR already attached"
            if argc != NJ + 1:
                return "ERR ATT needs 5 angles"
            vals = [self._num(a) for a in argv[1:]]
            if None in vals:
                return "ERR bad number"
            self.cur = [min(max(v, lo), hi) for v, lo, hi in zip(vals, self.lo, self.hi)]
            self.frm, self.to = list(self.cur), list(self.cur)
            self.attached, self.moving = True, False
            return "OK ATT " + self._pose(self.cur)
        if c == "DET":
            self.to = list(self.cur)
            self.attached, self.moving = False, False
            return "OK DET"
        if c == "SPD":
            if argc > 3:
                return "ERR SPD takes cap and default"
            cap, dflt = self.cap, self.dflt
            if argc >= 2:
                cap = self._num(argv[1])
                if cap is None or cap < 10 or cap > 720:
                    return "ERR cap is 10-720"
            if argc == 3:
                dflt = self._num(argv[2])
                if dflt is None or dflt < 1:
                    return "ERR default must be >= 1"
            self.cap, self.dflt = cap, min(dflt, cap)
            return "OK SPD %.1f %.1f" % (self.cap, self.dflt)
        if c == "POT":
            return "OK POT " + " ".join(str(k) for k in self.knobs)
        if c == "BAT":
            return "OK BAT 790"
        if c == "BTN":
            return "OK BTN 0"
        return "ERR unknown command"


# ----------------------------------------------------------------------------- the arm

def _load_json(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _save_json(path, data):
    try:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=1)
        os.replace(tmp, path)
        return True
    except OSError:
        return False


def _ask_board():
    if not sys.stdin.isatty():
        raise ArmError(
            "Could not tell which Adeept board this is from its USB chip.\n"
            "Add --board micro (micro-USB socket) or --board usbc (USB-C socket).")
    print("Which USB socket does the arm's board have?")
    print("  1) micro-USB   (Arm Drive Board V3.0)")
    print("  2) USB-C       (Control Board V4.0, has a small WiFi module)")
    while True:
        answer = input("Type 1 or 2: ").strip().lower()
        if answer in ("1", "micro", "m"):
            return "micro"
        if answer in ("2", "usbc", "c", "usb-c"):
            return "usbc"


def _angle(value):
    v = float(value)
    if not math.isfinite(v):
        raise ValueError("angle must be a finite number, got %r" % (value,))
    return v


class Arm:
    """
    One Adeept arm on a USB port.

        arm = Arm()                 finds the port and the board type by itself
        arm = Arm("COM5", "micro")  or say them
        arm = Arm(sim=True)         no hardware, a pretend arm

    Nothing moves when it connects. The first move switches the servos on: they jump to the
    pose the arm was last left in (or home), then move smoothly from there. When the script
    ends the arm holds its pose; relax() lets it go limp.
    """

    def __init__(self, port=None, board="auto", *, sim=False, speed=60.0, max_speed=240.0,
                 pins=None, trace=False, resume=True):
        self._port_arg = port
        self._board_arg = BOARD_ALIASES.get(str(board).lower(), board)
        if self._board_arg != "auto" and self._board_arg not in BOARDS:
            raise ArmError("Unknown board %r. Use micro, usbc or auto." % (board,))
        self.sim = bool(sim)
        self.speed = float(speed)            # degrees/second when a move gives no time
        self.max_speed = float(max_speed)    # degrees/second, enforced by the firmware
        self._pins_arg = tuple(int(p) for p in pins) if pins else None
        self.trace = bool(trace)
        self.resume = bool(resume)
        self.port = None
        self.board = None
        self.firmware = None
        self._link = None
        self._attached = False
        self._target = list(BOARDS["micro"]["home"])
        self._move_ms = 0
        self._last_save = 0.0
        self._state = _load_json(STATE_FILE) or {}
        self.connect()

    # -- context manager
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc_type is KeyboardInterrupt:
            try:
                self.stop()
            except ArmError:
                pass
        self.close()
        return False

    # -- facts about this arm
    @property
    def profile(self):
        return BOARDS[self.board]

    @property
    def pins(self):
        return self._pins_arg or self.profile["pins"]

    @property
    def limits(self):
        """(lowest, highest) allowed angle for each joint."""
        return self.profile["limits"]

    @property
    def home_pose(self):
        return list(self.profile["home"])

    # -- connecting
    def connect(self):
        if self.sim:
            self._link = SimLink()
            self.port = "sim"
            self.board = "micro" if self._board_arg == "auto" else self._board_arg
        else:
            device, info = find_port(self._port_arg)
            board = self._board_arg
            if board == "auto":
                if info is not None and info.board:
                    board = info.board
                elif self._state.get("port") == device and self._state.get("board") in BOARDS:
                    board = self._state["board"]
                else:
                    board = _ask_board()
            self.port, self.board = device, board
            self._link = SerialLink(device)
        try:
            self.firmware = self._handshake()
            self._configure()
        except BaseException:
            self._link.close()
            self._link = None
            raise

    def _handshake(self):
        """Wait for the firmware to answer ID. Returns its version number."""
        link = self._link
        for attempt in (1, 2):
            link.write("")                       # ends any half-typed line left on the board
            deadline = time.monotonic() + 4.0    # a board that just rebooted needs about 2 s
            while time.monotonic() < deadline:
                self._say("> ID")
                link.write("ID")
                until = time.monotonic() + 0.5
                while time.monotonic() < until:
                    reply = link.readline(max(0.0, until - time.monotonic()))
                    if reply is None:
                        break
                    self._say("< " + reply)
                    words = reply.split()
                    if words[:3] == ["OK", "ID", "ARMPY"] and len(words) >= 4 and words[3].isdigit():
                        return int(words[3])
            if attempt == 1:
                link.pulse_reset()
        raise NoFirmware(
            "The board on %s is not answering.\n"
            "  - First time? Put the firmware on it:  py arm.py flash\n"
            "  - If the board has a small switch marked Upload, it must be at 0 (the upload side).\n"
            "  - Close anything else using the port (Arduino IDE Serial Monitor)." % self.port)

    def _configure(self):
        if self.firmware != FIRMWARE_VERSION:
            log.warning("The board runs firmware v%s, this arm.py expects v%s. "
                        "Run 'py arm.py flash' to update it.", self.firmware, FIRMWARE_VERSION)
        want = [int(p) for p in self.pins]
        have = [int(float(x)) for x in self._cmd("PINS")]
        attached, _moving, pose = self._q()
        if have != want:
            if attached:
                self._cmd("DET")
                attached = False
            self._cmd("PINS " + " ".join(str(p) for p in want))
        for j, (lo, hi) in enumerate(self.limits):
            self._cmd("LIM %d %g %g" % (j + 1, lo, hi))
        self._cmd("SPD %g %g" % (self.max_speed, min(self.speed, self.max_speed)))
        self._attached = attached
        self._target = pose

    def resync(self):
        """Get back in step with the board after an error (it may have restarted)."""
        if self._link is None:
            raise ArmError("The arm is not connected.")
        self.firmware = self._handshake()
        self._configure()

    def close(self):
        """Hang up. The arm keeps holding whatever pose it is in."""
        if self._link is None:
            return
        try:
            if self._attached:
                self._remember(self._q()[2], force=True)
        except ArmError:
            pass
        self._link.close()
        self._link = None

    # -- low level
    def _say(self, text):
        if self.trace:
            print(text, file=sys.stderr)

    def _cmd(self, line, timeout=2.0):
        """Send one command, return the words of its OK reply after the command name."""
        if self._link is None:
            raise ArmError("The arm is not connected.")
        name = line.split()[0].upper()
        while True:                              # throw away anything left over from earlier
            stale = self._link.readline(0)
            if stale is None:
                break
            self._say("< " + stale + "   (ignored)")
            if stale.startswith("READY"):
                self._rebooted()
        self._say("> " + line)
        self._link.write(line)
        deadline = time.monotonic() + timeout
        while True:
            reply = self._link.readline(max(0.0, deadline - time.monotonic()))
            if reply is None:
                raise ArmError("The arm did not answer %s. Is it still plugged in?" % name)
            self._say("< " + reply)
            words = reply.split()
            if words[:2] == ["OK", name]:
                return words[2:]
            if words[:1] == ["ERR"]:
                raise ArmError("The arm refused '%s': %s" % (line, " ".join(words[1:])))
            if words[:1] == ["READY"]:
                self._rebooted()

    def _rebooted(self):
        self._attached = False
        raise ArmError(
            "The arm's board restarted by itself. That is nearly always the servos pulling the\n"
            "power down: check the batteries are in and charged and the board's power switch\n"
            "is ON (USB alone cannot run the servos). Then run the command again.")

    def _q(self):
        words = self._cmd("Q")
        if len(words) != 2 + NJ:
            raise ArmError("Unexpected reply from the arm: %s" % " ".join(words))
        return words[0] == "1", words[1] == "1", [float(x) for x in words[2:]]

    def _remember(self, pose, force=False):
        now = time.monotonic()
        if not force and now - self._last_save < 1.0:
            return
        self._last_save = now
        if self.sim:
            return
        self._state = {"port": self.port, "board": self.board, "pose": [round(a, 1) for a in pose]}
        _save_json(STATE_FILE, self._state)

    # -- power
    @property
    def powered(self):
        """True when the servos are switched on and holding."""
        return self._attached

    def power_on(self, pose=None):
        """
        Switch the servos on. They jump straight to `pose`; left out, that is the pose the
        arm was last left in, or home the first time. Returns the pose.
        """
        if self._attached:
            return self.pose()
        if pose is None:
            saved = self._state.get("pose")
            if (self.resume and not self.sim and self._state.get("board") == self.board
                    and isinstance(saved, list) and len(saved) == NJ):
                pose = saved
            else:
                pose = self.home_pose
        words = self._cmd("ATT " + " ".join("%.1f" % _angle(a) for a in pose), timeout=5.0)
        self._attached = True
        self._target = [float(x) for x in words[:NJ]]
        self._remember(self._target, force=True)
        return list(self._target)

    def relax(self):
        """Switch the servos off. The arm goes limp and will sag."""
        self._cmd("DET")
        self._attached = False

    # -- reading
    def pose(self):
        """Angles the servos are being told right now: [base, shoulder, elbow, wrist, gripper]."""
        return self._q()[2]

    def is_moving(self):
        return self._q()[1]

    def status(self):
        """(servos on?, moving?, pose) from one question to the board."""
        attached, moving, pose = self._q()
        self._attached = attached
        return attached, moving, pose

    def set_speed(self, speed=None, max_speed=None):
        """Change the default speed and/or the speed cap, both in degrees/second."""
        if speed is not None:
            self.speed = float(speed)
        if max_speed is not None:
            self.max_speed = float(max_speed)
        self._cmd("SPD %g %g" % (self.max_speed, min(self.speed, self.max_speed)))

    def knobs(self):
        """The five knobs on the board, raw 0-1023 each."""
        return [int(x) for x in self._cmd("POT")]

    def knob_angles(self):
        """The knobs turned into joint angles the way Adeept's knob sketch does it."""
        return [lo + k / 1023.0 * (hi - lo) for k, (lo, hi) in zip(self.knobs(), self.limits)]

    def button(self):
        """True while the board's push button is held down."""
        return self._cmd("BTN")[0] == "1"

    def battery_volts(self):
        """Battery voltage, or None on the micro-USB board (it cannot measure it)."""
        if not self.profile["battery"]:
            return None
        return int(self._cmd("BAT")[0]) / 1023.0 * 5.1 * 2.0

    # -- moving
    def move(self, base=None, shoulder=None, elbow=None, wrist=None, gripper=None, *,
             seconds=None, speed=None, wait=True, smooth=True):
        """
        Move the named joints to these angles; joints left out stay where they are.
        All joints arrive together. Give `seconds` for the whole move, or `speed` in
        degrees/second, or neither for the default speed. wait=False returns at once.
        """
        return self.move_to([base, shoulder, elbow, wrist, gripper],
                            seconds=seconds, speed=speed, wait=wait, smooth=smooth)

    def move_to(self, angles, *, seconds=None, speed=None, wait=True, smooth=True):
        """Like move(), with the five angles as a list. None leaves that joint alone."""
        angles = list(angles)
        if len(angles) != NJ:
            raise ValueError("need %d angles (%s)" % (NJ, ", ".join(JOINTS)))
        asked = [None if a is None else _angle(a) for a in angles]
        if not self._attached:
            self.power_on()
        ms = None
        if seconds is not None:
            if not (0 <= float(seconds) <= 600):
                raise ValueError("seconds must be between 0 and 600")
            ms = int(round(float(seconds) * 1000))
        elif speed is not None:
            if float(speed) <= 0:
                raise ValueError("speed must be above 0")
            now = self.pose()
            deltas = [abs(a - c) for a, c in zip(asked, now) if a is not None]
            ms = int(round(max(deltas) / float(speed) * 1000)) if deltas else 0
        line = ("MOVE " if smooth else "LINE ") + " ".join(
            "-" if a is None else "%.1f" % a for a in asked)
        if ms is not None:
            line += " %d" % ms
        words = self._cmd(line)
        self._move_ms = int(words[0])
        self._target = [float(x) for x in words[1:1 + NJ]]
        for name, want, got, (lo, hi) in zip(JOINTS, asked, self._target, self.limits):
            if want is not None and abs(want - got) > 0.05:
                log.warning("%s asked for %g, limited to %g (range %g-%g)", name, want, got, lo, hi)
        if wait:
            return self.wait()
        return list(self._target)

    def wait(self, timeout=None):
        """Block until the arm has stopped. Returns the pose it stopped in."""
        budget = self._move_ms / 1000.0 + 3.0 if timeout is None else float(timeout)
        deadline = time.monotonic() + budget
        while True:
            _attached, moving, pose = self._q()
            if not moving:
                self._target = pose
                self._remember(pose)
                return pose
            if time.monotonic() > deadline:
                raise ArmError("The move did not finish in time.")
            time.sleep(0.04)

    def stop(self):
        """Freeze right now, mid-move."""
        words = self._cmd("STOP")
        self._target = [float(x) for x in words[:NJ]]
        return list(self._target)

    def home(self, **kw):
        """Go to the home pose (every servo at 90, the pose the arm was assembled in)."""
        return self.move_to(self.home_pose, **kw)

    def grip(self, what, **kw):
        """grip("open"), grip("close"), or grip(angle)."""
        if isinstance(what, str):
            word = what.strip().lower()
            if word in ("open", "o"):
                what = self.profile["grip_open"]
            elif word in ("close", "closed", "shut", "c"):
                what = self.profile["grip_closed"]
            else:
                what = _angle(word)
        return self.move(gripper=what, **kw)

    def play(self, waypoints, *, seconds=None, speed=None, pause=0.0, loops=1):
        """Run through a list of poses. Each is 5 angles, or {"pose": [...], "seconds": s, "pause": p}."""
        for _ in range(int(loops)):
            for wp in waypoints:
                if isinstance(wp, dict):
                    self.move_to(wp["pose"], seconds=wp.get("seconds", seconds), speed=speed)
                    time.sleep(float(wp.get("pause", pause)))
                else:
                    self.move_to(wp, seconds=seconds, speed=speed)
                    time.sleep(pause)


# ----------------------------------------------------------------------------- flashing

def parse_intel_hex(text):
    """Intel HEX text -> bytes of flash contents starting at address 0."""
    mem = {}
    upper = 0
    for n, raw in enumerate(text.splitlines(), 1):
        s = raw.strip()
        if not s:
            continue
        try:
            if s[0] != ":":
                raise ValueError
            rec = bytes.fromhex(s[1:])
        except ValueError:
            raise ArmError("Firmware file, line %d: not Intel HEX." % n)
        if len(rec) < 5 or rec[0] != len(rec) - 5 or sum(rec) & 0xFF:
            raise ArmError("Firmware file, line %d: damaged record." % n)
        addr, kind, data = (rec[1] << 8) | rec[2], rec[3], rec[4:-1]
        if kind == 0:
            for i, b in enumerate(data):
                mem[upper + addr + i] = b
        elif kind == 1:
            break
        elif kind == 2:
            upper = ((data[0] << 8) | data[1]) << 4
        elif kind == 4:
            upper = ((data[0] << 8) | data[1]) << 16
    if not mem:
        raise ArmError("Firmware file has no data in it.")
    image = bytearray(b"\xff" * (max(mem) + 1))
    for a, b in mem.items():
        image[a] = b
    return bytes(image)


class Uploader:
    """
    Writes a program to the board through its Arduino Uno bootloader (STK500v1, the same
    conversation the Arduino IDE's Upload button has), so the IDE is not needed.
    """

    PAGE = 128
    MAX_SIZE = 32256                 # flash below the Uno bootloader
    CHIPS = {b"\x1e\x95\x0f": "ATmega328P", b"\x1e\x95\x14": "ATmega328", b"\x1e\x95\x16": "ATmega328PB"}
    SYNC = b"\x30\x20"
    IN_SYNC_OK = b"\x14\x10"

    def __init__(self, port, say=print):
        self._serial = _pyserial()
        self.port = port
        self.say = say
        self.ser = None

    def _open(self, baud):
        ser = self._serial.Serial()
        ser.port = self.port
        ser.baudrate = baud
        ser.timeout = 0.45
        ser.write_timeout = 2
        ser.dtr = False
        ser.rts = False
        try:
            ser.open()
        except self._serial.SerialException as e:
            raise ArmError(
                "Could not open %s: %s\nClose anything else using the port "
                "(Arduino IDE Serial Monitor) and try again." % (self.port, e))
        self.ser = ser

    def _lines(self, level):
        try:
            self.ser.dtr = level
            self.ser.rts = level
        except (self._serial.SerialException, OSError):
            pass

    def _sync(self, tries):
        """
        Send the bootloader's 'are you there' until it answers. One pair every 0.45 s:
        the bootloader is deaf for its first ~0.4 s and can only hold one pair in that time,
        and it gives up 1 s after it starts listening.
        """
        for _ in range(tries):
            self.ser.write(self.SYNC)
            if self.ser.read(2) == self.IN_SYNC_OK:
                return True
            self.ser.reset_input_buffer()
        return False

    def _enter_bootloader(self):
        self._lines(False)
        time.sleep(0.25)
        self._lines(True)                # this edge is what resets the board
        time.sleep(0.30)                 # let the chip start before the first byte goes out
        self.ser.reset_input_buffer()
        if self._sync(6):
            return True
        self.say("No answer yet. Press the RESET button on the board once, now.")
        return self._sync(22)

    def _ask(self, command, reply_len=0, timeout=1.0):
        self.ser.timeout = timeout
        self.ser.write(command + b"\x20")
        got = self.ser.read(reply_len + 2)
        if len(got) != reply_len + 2 or got[:1] != b"\x14" or got[-1:] != b"\x10":
            raise ArmError("The upload lost step with the board (got %r). Run flash again." % (got,))
        return got[1:-1]

    def program(self, image):
        if len(image) > self.MAX_SIZE:
            raise ArmError("Firmware is too big for the board (%d bytes)." % len(image))
        if len(image) % self.PAGE:
            image = image + b"\xff" * (self.PAGE - len(image) % self.PAGE)
        last_error = None
        for baud in (115200, 57600):
            self._open(baud)
            try:
                self.say("Resetting the board on %s ..." % self.port)
                if not self._enter_bootloader():
                    last_error = ArmError(
                        "The board's bootloader did not answer on %s.\n"
                        "  - If the board has a small switch marked Upload, put it at 0 (upload side).\n"
                        "  - Try again and press the board's RESET button when asked.\n"
                        "  - Or upload firmware/arm_firmware/arm_firmware.ino from the Arduino IDE\n"
                        "    (Tools > Board > Arduino Uno)." % self.port)
                    continue
                chip = self._ask(b"\x75", 3)
                if chip not in self.CHIPS:
                    raise ArmError("Unexpected chip %s on %s: this is not the arm's board."
                                   % (chip.hex(), self.port))
                self._ask(b"\x50")
                pages = range(0, len(image), self.PAGE)
                self.say("Writing %d bytes to the %s ..." % (len(image), self.CHIPS[chip]))
                for addr in pages:
                    self._ask(b"\x55" + (addr // 2).to_bytes(2, "little"))
                    self._ask(b"\x64" + self.PAGE.to_bytes(2, "big") + b"F" + image[addr:addr + self.PAGE])
                self.say("Checking ...")
                for addr in pages:
                    self._ask(b"\x55" + (addr // 2).to_bytes(2, "little"))
                    back = self._ask(b"\x74" + self.PAGE.to_bytes(2, "big") + b"F", self.PAGE)
                    if back != image[addr:addr + self.PAGE]:
                        raise ArmError("What the board holds at 0x%04x differs from what was sent. "
                                       "Run flash again." % addr)
                self._ask(b"\x51")       # leave the bootloader: the new program starts
                return
            finally:
                self._lines(False)
                self.ser.close()
        raise last_error


# The compiled firmware (firmware/arm_firmware/arm_firmware.ino built for Arduino Uno),
# Intel HEX, zlib-compressed, base64. Filled in by the build step; do not edit by hand.
# BEGIN FIRMWARE
FIRMWARE_HEX = (
    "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"
    "YzbC0+U3ueQXt/jOX+Ji/IR7+h9s5//+HxEnPQc="
)
# END FIRMWARE


def firmware_image(path=None):
    if path:
        try:
            with open(path, "r", encoding="ascii", errors="replace") as f:
                text = f.read()
        except OSError as e:
            raise ArmError("Could not read %s: %s" % (path, e))
    elif FIRMWARE_HEX:
        text = zlib.decompress(base64.b64decode(FIRMWARE_HEX)).decode("ascii")
    else:
        raise ArmError("This copy of arm.py has no firmware inside. Pass one with --hex FILE.")
    return parse_intel_hex(text)


# ----------------------------------------------------------------------------- keyboard

class Keys:
    """Single key presses without Enter, on Windows and on Mac/Linux."""

    def __enter__(self):
        if not sys.stdin.isatty():
            raise ArmError("This needs a real terminal window (it reads single key presses).")
        if os.name == "nt":
            import msvcrt
            self._ms = msvcrt
        else:
            import termios
            import tty
            self._termios = termios
            self._fd = sys.stdin.fileno()
            self._old = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
        return self

    def __exit__(self, *exc):
        if os.name != "nt":
            self._termios.tcsetattr(self._fd, self._termios.TCSADRAIN, self._old)
        return False

    def get(self, timeout=None):
        """The next key as a string, or None if `timeout` seconds pass first."""
        if os.name == "nt":
            end = None if timeout is None else time.monotonic() + timeout
            while True:
                if self._ms.kbhit():
                    ch = self._ms.getwch()
                    if ch in ("\x00", "\xe0"):      # arrow or function key: skip its second half
                        self._ms.getwch()
                        continue
                    return ch
                if end is not None and time.monotonic() >= end:
                    return None
                time.sleep(0.01)
        import select
        ready, _, _ = select.select([self._fd], [], [], timeout)
        if not ready:
            return None
        return os.read(self._fd, 1).decode("ascii", "replace")


# ----------------------------------------------------------------------------- commands

def _fmt_pose(pose):
    return "  ".join("%s %5.1f" % (n, a) for n, a in zip(JOINTS, pose))


def _joint_index(name):
    name = name.strip().lower()
    if name.isdigit() and 1 <= int(name) <= NJ:
        return int(name) - 1
    hits = [i for i, j in enumerate(JOINTS) if j.startswith(name)] if name else []
    if len(hits) != 1:
        raise ArmError("Unknown joint %r. Joints: %s." % (name, ", ".join(JOINTS)))
    return hits[0]


def parse_targets(tokens, current):
    """
    'base=120 elbow=+10' or five bare values ('90 - - - 35') -> list of 5, None = leave alone.
    A value with a sign is relative to where the joint is now.
    """
    target = [None] * NJ
    if tokens and all("=" not in t for t in tokens):
        if len(tokens) != NJ:
            raise ArmError("Give all %d angles (use - to leave one alone), or name them: base=120"
                           % NJ)
        pairs = [(i, t) for i, t in enumerate(tokens) if t not in ("-", "_")]
    else:
        pairs = []
        for t in tokens:
            name, _, value = t.partition("=")
            pairs.append((_joint_index(name), value))
    if not pairs:
        raise ArmError("Nothing to move. Example:  py arm.py move base=120 elbow=60")
    for i, value in pairs:
        try:
            number = float(value)
        except ValueError:
            raise ArmError("%r is not an angle." % (value,))
        target[i] = current[i] + number if value[:1] in "+-" else number
    return target


def cmd_ports(args):
    ports = list_ports()
    if not ports:
        print("No serial ports found.")
    for p in ports:
        if p.board:
            note = "<- the arm: " + BOARDS[p.board]["label"]
        elif p.likely_arm:
            note = "<- probably the arm (unrecognised USB chip, use --board)"
        else:
            note = ""
        print("%-14s %-40s %s" % (p.device, p.description[:40], note))
    if not any(p.likely_arm for p in ports):
        problem = driver_problem()
        if problem is not None:
            print("\n" + str(NoDriver(problem)))


def flash_board(port, image=None):
    """Write the firmware to the board on `port` and wait until it answers. Returns its version."""
    if image is None:
        image = firmware_image()
    Uploader(port).program(image)
    print("Written and checked. Starting it ...")
    link = SerialLink(port)
    try:
        deadline = time.monotonic() + 6.0
        version = None
        while version is None and time.monotonic() < deadline:
            link.write("ID")
            reply = link.readline(0.5)
            while reply is not None and version is None:
                words = reply.split()
                if words[:3] == ["OK", "ID", "ARMPY"] and len(words) >= 4:
                    version = words[3]
                else:
                    reply = link.readline(0.2)
    finally:
        link.close()
    if version is None:
        raise ArmError("The firmware was written but is not answering. Unplug the USB cable, "
                       "plug it back in, and try again.")
    return version


def cmd_driver(args):
    if not _on_windows():
        print("Only Windows needs this. Mac and Linux talk to the arm's USB chip as they are.")
        return
    arms = [p for p in list_ports() if p.likely_arm]
    if arms:
        print("The driver is fine: the arm is on %s (%s)." % (arms[0].device, arms[0].description))
        return
    problem = driver_problem()
    if problem is None:
        raise ArmError("Windows does not see the arm's USB chip at all. Check that the board is\n"
                       "plugged in and that the USB cable carries data (not a charge-only one).")
    if problem[0] not in DRIVER_PIDS:
        raise NoDriver(problem)
    print("Windows sees the arm's USB chip (\"%s\") without a driver." % problem[1])
    install_driver()
    print("The driver is installed. Next:  py arm.py start")


def cmd_flash(args):
    image = firmware_image(args.hex)
    port, _info = find_port(args.port)
    print("Putting the arm firmware on %s. This replaces the sketch that is on the board now" % port)
    print("(Adeept's own sketches can be put back any time from the Arduino IDE).")
    version = flash_board(port, image)
    print("Firmware v%s is running. Next:  py arm.py check" % version)


def _open_arm(args, port=None):
    pins = None
    if args.pins:
        try:
            pins = [int(p) for p in args.pins.replace(",", " ").split()]
        except ValueError:
            raise ArmError("--pins wants five pin numbers, like 9,6,5,3,11")
        if len(pins) != NJ:
            raise ArmError("--pins wants five pin numbers, like 9,6,5,3,11")
    return Arm(port or args.port, args.board, sim=args.sim, speed=args.speed, pins=pins,
               trace=args.trace, resume=not args.no_resume)


def cmd_check(arm, args):
    print("Port:      %s" % arm.port)
    print("Board:     %s" % arm.profile["label"])
    print("Pins:      %s" % "  ".join("%s=D%d" % (n, p) for n, p in zip(JOINTS, arm.pins)))
    print("Firmware:  v%s" % arm.firmware)
    attached, moving, pose = arm._q()
    if attached:
        print("Servos:    on%s, at %s" % (" and moving" if moving else "", _fmt_pose(pose)))
    else:
        print("Servos:    off (limp) until the first move")
    print("Knobs:     %s" % " ".join(str(k) for k in arm.knobs()))
    volts = arm.battery_volts()
    if volts is not None:
        if volts < 1.0:
            print("Battery:   not detected - the servos need the batteries in and the switch ON")
        else:
            print("Battery:   %.1f V%s" % (volts, "  (low, charge it)" if volts < 6.6 else ""))
    print("All good. If the board or pins above are wrong, add --board micro or --board usbc.")
    print("Next:  py arm.py wiggle   (moves each joint a little, one at a time)")


def cmd_where(arm, args):
    attached, _moving, pose = arm._q()
    print(_fmt_pose(pose) + ("" if attached else "   (servos off)"))


def cmd_home(arm, args):
    print(_fmt_pose(arm.home(seconds=args.seconds)))


def cmd_relax(arm, args):
    arm.relax()
    print("Servos off. The arm is limp.")


def cmd_move(arm, args):
    current = arm.power_on()
    target = parse_targets(args.targets, current)
    print(_fmt_pose(arm.move_to(target, seconds=args.seconds)))


def cmd_grip(arm, args):
    print(_fmt_pose(arm.grip(args.what, seconds=args.seconds)))


def cmd_wiggle(arm, args):
    print("Each joint moves a little, one at a time. Watch that the right one moves.")
    pose = arm.power_on()
    for i, name in enumerate(JOINTS):
        lo, hi = arm.limits[i]
        a = pose[i]
        up = min(a + args.size, hi)
        down = max(a - args.size, lo)
        print("  %-9s (pin D%d)" % (name, arm.pins[i]))
        for value in (up, down, a):
            step = [None] * NJ
            step[i] = value
            arm.move_to(step, seconds=0.6)
        time.sleep(0.4)
    print("If a different joint moved than the one named, the board type is wrong:")
    print("try --board micro or --board usbc, or check which socket each servo is plugged into.")


def cmd_demo(arm, args):
    print("Demo: small moves around home. Ctrl+C freezes the arm.")
    arm.home()
    for name, a, b in (("base", 60, 120), ("shoulder", 75, 105), ("elbow", 65, 115), ("wrist", 45, 135)):
        print("  " + name)
        for value in (a, b, 90):
            arm.move(**{name: value})
    print("  gripper")
    arm.grip("open")
    arm.grip("close")
    arm.grip("open")
    arm.home()
    print("Done.")


def _load_waypoints(path):
    data = _load_json(path)
    if data is None:
        raise ArmError("Could not read waypoints from %s" % path)
    points = data.get("waypoints") if isinstance(data, dict) else data
    if not isinstance(points, list) or not points:
        raise ArmError("%s has no waypoints in it." % path)
    return points


def cmd_play(arm, args):
    points = _load_waypoints(args.file)
    print("Playing %d waypoints from %s, %d time(s). Ctrl+C freezes the arm." %
          (len(points), args.file, args.loops))
    arm.play(points, seconds=args.seconds, pause=args.pause, loops=args.loops)
    print("Done.")


JOG_KEYS = {"q": (0, +1), "a": (0, -1), "w": (1, +1), "s": (1, -1), "e": (2, +1), "d": (2, -1),
            "r": (3, +1), "f": (3, -1), "t": (4, +1), "g": (4, -1)}

JOG_HELP = """\
Keys (hold one down to keep moving):
  q / a  base        w / s  shoulder     e / d  elbow
  r / f  wrist       t / g  gripper open / close
  [ / ]  smaller / bigger step           h  home
  space  remember this pose              p  play the remembered poses
  x      quit, arm holds its pose        z  quit and let the arm go limp
"""


def _status(text):
    sys.stdout.write("\r" + text.ljust(78)[:78])
    sys.stdout.flush()


def _save_waypoints(arm, waypoints, path):
    if not waypoints:
        return
    if _save_json(path, {"board": arm.board, "joints": list(JOINTS), "waypoints": waypoints}):
        print("Saved %d poses to %s. Replay with:  py arm.py play" % (len(waypoints), path))
    else:
        print("Could not write %s" % path)


def cmd_jog(arm, args):
    step = float(args.step)
    waypoints = []
    print(JOG_HELP)
    pose = arm.power_on()
    with Keys() as keys:
        while True:
            _status("%s | step %g | saved %d" % (_fmt_pose(pose), step, len(waypoints)))
            key = keys.get()
            if key in ("x", "X", "\x1b", "\x03"):
                break
            if key in ("z", "Z"):
                arm.relax()
                break
            key = key.lower()
            if key in JOG_KEYS:
                joint, sign = JOG_KEYS[key]
                lo, hi = arm.limits[joint]
                now = arm.pose()
                target = [None] * NJ
                target[joint] = min(max(now[joint] + sign * step, lo), hi)
                # Aim one step ahead of where the joint is right now, so a held key gives a
                # steady speed and letting go stops it within one step.
                pose = arm.move_to(target, seconds=step / args.jog_speed, wait=False, smooth=False)
            elif key == "[":
                step = max(1.0, step - 1.0)
            elif key == "]":
                step = min(20.0, step + 1.0)
            elif key == "h":
                pose = arm.home()
            elif key == " ":
                pose = arm.wait()
                waypoints.append([round(a, 1) for a in pose])
            elif key == "p" and waypoints:
                _status("playing %d poses ..." % len(waypoints))
                arm.play(waypoints)
                pose = arm.pose()
    print()
    if arm.powered:
        arm.wait()
    _save_waypoints(arm, waypoints, args.out)


def cmd_knobs(arm, args):
    print("The five knobs on the board now drive the arm (base, shoulder, elbow, wrist, gripper).")
    print("space or the board's button = remember this pose     x = quit")
    waypoints = []
    arm.power_on()
    smooth = arm.knob_angles()
    arm.move_to(smooth, seconds=1.5)             # ease to where the knobs point
    sent = list(smooth)
    was_down = False
    with Keys() as keys:
        while True:
            raw = arm.knob_angles()
            smooth = [s + 0.5 * (r - s) for s, r in zip(smooth, raw)]
            if max(abs(s - o) for s, o in zip(smooth, sent)) >= 1.0:     # ignore knob jitter
                sent = list(smooth)
                arm.move_to(sent, seconds=0.08, wait=False, smooth=False)
            down = arm.button()
            key = keys.get(0.03)
            if key in ("x", "X", "\x1b", "\x03"):
                break
            if key == " " or (down and not was_down):
                waypoints.append([round(a, 1) for a in arm.wait()])
            was_down = down
            _status("%s | saved %d" % (_fmt_pose(sent), len(waypoints)))
    print()
    arm.wait()
    _save_waypoints(arm, waypoints, args.out)


# ----------------------------------------------------------------------------- mouse control

MOUSE_FILE = os.path.join(HERE, "mouse_settings.json")


class MouseDrive:
    """
    What the mouse window does to the arm. Drags nudge a target pose and tick() keeps sending
    the arm after it. There is no window code in here, so a test can drive it.
    """

    PADS = ((0, 1), (3, 2))      # pad 0: base left-right, shoulder up-down. pad 1: wrist, elbow
    WHEEL_STEP = 3.0             # gripper degrees per notch of the wheel

    def __init__(self, arm, waypoint_file=None, settings_file=None):
        self.arm = arm
        self.waypoint_file = waypoint_file or WAYPOINT_FILE
        self.settings_file = settings_file or MOUSE_FILE
        saved = _load_json(self.settings_file)
        saved = saved if isinstance(saved, dict) else {}
        flip = saved.get("flip")
        ok = isinstance(flip, list) and len(flip) == NJ - 1
        self.flip = [bool(f) for f in flip] if ok else [False] * (NJ - 1)   # base..wrist
        try:
            self.speed = min(max(float(saved.get("speed", 90.0)), 20.0), 240.0)
        except (TypeError, ValueError):
            self.speed = 90.0
        self.waypoints = self._read_waypoints()
        self.playlist = []           # poses still to visit while playing
        self.playing = False         # True from Play until the last pose is reached
        self.error = None            # text of the last arm problem, until recover()
        self.target = None           # where the mouse wants the arm; None while the servos are off
        self.sent = None             # the last target the board was given
        self.actual = [float(a) for a in arm.home_pose]
        self.moving = False
        self._eased = False
        self._speed_sent = None
        self._before = (arm.speed, arm.max_speed)
        self.refresh()

    # -- talking to the arm
    def _try(self, call, *args, **kw):
        """One call to the arm. An arm problem becomes self.error and None comes back."""
        if self.error:
            return None
        try:
            return call(*args, **kw)
        except ArmError as e:
            self.error = str(e)
            self.playlist, self.playing = [], False
            return None

    def refresh(self):
        """Ask the board where it is."""
        got = self._try(self.arm.status)
        if got is None:
            return
        powered, self.moving, self.actual = got
        if not powered:
            self.target = self.sent = None
            self.playlist, self.playing = [], False
        elif self.target is None:                # the servos were already on
            if self.moving:
                self.actual = self._try(self.arm.stop) or self.actual
                self.moving = False
            self.target = list(self.actual)
            self.sent = [round(a, 1) for a in self.actual]

    def tick(self):
        """Call this about 25 times a second."""
        self.refresh()
        if self.error or self.target is None:
            return
        if self._speed_sent != self.speed:
            self._try(self.arm.set_speed, speed=min(60.0, self.speed), max_speed=self.speed)
            if self.error:
                return
            self._speed_sent = self.speed
        if self.playing:
            if self.moving:
                return
            if not self.playlist:
                self.playing = False             # arrived at the last one
                return
            got = self._try(self.arm.move_to, self.playlist.pop(0), wait=False)
            if got is not None:
                self.target = list(got)
                self.sent = [round(a, 1) for a in got]
                self.moving = True
            return
        want = [round(a, 1) for a in self.target]
        if want != self.sent:
            eased, self._eased = self._eased, False
            if eased:
                got = self._try(self.arm.move_to, want, wait=False)
            else:                                # chase the mouse at a steady speed
                got = self._try(self.arm.move_to, want, seconds=0.06, wait=False, smooth=False)
            if got is not None:
                self.sent = want
                self.moving = True

    def recover(self):
        """After an arm problem: get back in step with the board."""
        self.error = None
        try:
            self.arm.resync()
        except ArmError as e:
            self.error = str(e)
            return
        self.target = self.sent = None
        self._speed_sent = None
        self.refresh()

    def power(self, on):
        """Servos on (the arm jumps to its start pose) or off (it goes limp)."""
        if on:
            pose = self._try(self.arm.power_on)
            if pose is not None:
                self.actual = list(pose)
                self.target = list(pose)
                self.sent = [round(a, 1) for a in pose]
        else:
            self._try(self.arm.relax)
            self.target = self.sent = None
            self.playlist, self.playing = [], False

    # -- what the mouse does
    def _ready(self):
        if self.target is None or self.error:
            return False
        self.playlist, self.playing = [], False  # touching the arm ends a replay
        return True

    def drag(self, pad, right, down):
        """The mouse moved while held on a pad; right and down are fractions of the pad's size."""
        if not self._ready():
            return
        jx, jy = self.PADS[pad]
        for j, part in ((jx, right), (jy, -down)):
            lo, hi = self.arm.limits[j]
            if self.flip[j]:
                part = -part
            self.target[j] = min(max(self.target[j] + part * (hi - lo), lo), hi)

    def spot(self, pad, pose):
        """Where `pose` sits on a pad, as (right, down) fractions from 0 to 1, for drawing it."""
        out = []
        for j, upward in zip(self.PADS[pad], (False, True)):
            lo, hi = self.arm.limits[j]
            f = (pose[j] - lo) / float(hi - lo)
            if self.flip[j]:
                f = 1.0 - f
            out.append(1.0 - f if upward else f)
        return tuple(out)

    @property
    def gripped(self):
        """True when the gripper is nearer closed than open."""
        if self.target is None:
            return False
        g = self.target[NJ - 1]
        return abs(g - self.arm.profile["grip_closed"]) < abs(g - self.arm.profile["grip_open"])

    def grip(self, close=None):
        """Close or open the gripper. With nothing given: whichever it is not doing now."""
        if not self._ready():
            return
        if close is None:
            close = not self.gripped
        self.target[NJ - 1] = float(self.arm.profile["grip_closed" if close else "grip_open"])

    def wheel(self, notches):
        """The wheel opens (+) or closes (-) the gripper a little at a time."""
        if not self._ready():
            return
        lo, hi = self.arm.limits[NJ - 1]
        self.target[NJ - 1] = min(max(self.target[NJ - 1] + notches * self.WHEEL_STEP, lo), hi)

    def home(self):
        """The four arm joints go to 90. The gripper keeps hold of whatever it has."""
        if not self._ready():
            return
        self.target = [float(a) for a in self.arm.home_pose[:NJ - 1]] + [self.target[NJ - 1]]
        self._eased = True

    def remember(self):
        if self.target is None:
            return
        self.waypoints.append([round(a, 1) for a in self.target])
        self._write_waypoints()

    def forget(self):
        self.waypoints = []
        self._write_waypoints()

    def play(self):
        if self._ready() and self.waypoints:
            self.playlist = [list(p) for p in self.waypoints]
            self.playing = True

    # -- files
    def _read_waypoints(self):
        data = _load_json(self.waypoint_file)
        points = data.get("waypoints") if isinstance(data, dict) else data
        good = []
        for p in points if isinstance(points, list) else []:
            if isinstance(p, dict):
                p = p.get("pose")
            try:
                pose = [float(a) for a in p]
            except (TypeError, ValueError):
                continue
            if len(pose) == NJ:
                good.append(pose)
        return good

    def _write_waypoints(self):
        _save_json(self.waypoint_file, {"board": self.arm.board, "joints": list(JOINTS),
                                        "waypoints": self.waypoints})

    def save(self):
        _save_json(self.settings_file, {"flip": self.flip, "speed": self.speed})

    def close(self):
        """Keep the settings and put the arm's speeds back the way they were."""
        self.save()
        if self._speed_sent is not None:
            self._try(self.arm.set_speed, speed=self._before[0], max_speed=self._before[1])


class MouseWindow:
    """The window: two pads to drag on, a grip button and a row of buttons."""

    PAD = 250                    # pixels, each pad is square
    TICK_MS = 40

    def __init__(self, arm, visible=True):
        try:
            import tkinter as tk
        except ImportError:
            raise ArmError("The mouse window needs tkinter, which this Python does not have.\n"
                           "Install Python from python.org with the default options, or use the\n"
                           "keyboard instead:  py arm.py jog")
        try:
            self.root = root = tk.Tk()
        except tk.TclError as e:
            raise ArmError("Could not open a window: %s" % e)
        if not visible:
            root.withdraw()
        self.drive = drive = MouseDrive(arm)
        self.closed = False
        self.interrupted = False
        self._last = None
        self._timer = None
        P = self.PAD
        root.title("Adeept arm - mouse control")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.status = tk.Label(root, height=3, anchor="nw", justify="left", padx=10, pady=6,
                               wraplength=2 * P + 150)
        self.status.pack(fill="x")
        self._ink = self.status.cget("fg")       # the normal text colour, whatever the theme

        row = tk.Frame(root, padx=10)
        row.pack()
        self.pads, self.readouts = [], []
        for i, (across, updown) in enumerate((("BASE", "SHOULDER"), ("WRIST", "ELBOW"))):
            box = tk.Frame(row)
            box.pack(side="left", padx=(0, 12))
            tk.Label(box, text="left-right: %s     up-down: %s" % (across, updown)).pack()
            c = tk.Canvas(box, width=P, height=P, bg="#eef1f5", highlightthickness=1,
                          highlightbackground="#8a93a0", cursor="fleur")
            c.pack()
            c.create_line(P // 2, 0, P // 2, P, fill="#d3d9e2")
            c.create_line(0, P // 2, P, P // 2, fill="#d3d9e2")
            ring = c.create_oval(0, 0, 0, 0, outline="#8a93a0", width=2)
            dot = c.create_oval(0, 0, 0, 0, fill="#1f6feb", outline="")
            note = c.create_text(P // 2, P // 2, text="", fill="#5b6472", justify="center")
            c.bind("<ButtonPress-1>", lambda e, i=i: self.press(i, e))
            c.bind("<B1-Motion>", lambda e, i=i: self.motion(i, e))
            c.bind("<ButtonRelease-1>", self.release)
            read = tk.Label(box, text="")
            read.pack()
            self.pads.append((c, ring, dot, note))
            self.readouts.append(read)

        side = tk.Frame(row)
        side.pack(side="left", fill="y")
        tk.Label(side, text="GRIPPER").pack()
        self.grip_button = tk.Button(side, text="", width=14, height=6, command=self.click_grip)
        self.grip_button.pack()
        self.grip_read = tk.Label(side, text="")
        self.grip_read.pack()
        tk.Label(side, justify="center",
                 text="right-click anywhere:\ngrip / let go\n\nwheel: a little\nat a time").pack(pady=(10, 0))

        bar = tk.Frame(root, padx=10, pady=8)
        bar.pack(fill="x")
        self.power_button = tk.Button(bar, text="", width=18, command=self.click_power)
        self.power_button.pack(side="left")
        tk.Button(bar, text="Home", command=self.click(drive.home)).pack(side="left", padx=(8, 0))
        tk.Button(bar, text="Remember pose", command=self.click(drive.remember)).pack(side="left", padx=(8, 0))
        self.play_button = tk.Button(bar, text="Play", width=8, command=self.click(drive.play))
        self.play_button.pack(side="left", padx=(8, 0))
        tk.Button(bar, text="Forget poses", command=self.click(drive.forget)).pack(side="left", padx=(8, 0))
        tk.Label(bar, text="Speed").pack(side="left", padx=(14, 2))
        self.speed = tk.Scale(bar, from_=20, to=240, orient="horizontal", length=130,
                              showvalue=False)
        self.speed.set(drive.speed)
        self.speed.pack(side="left")

        flips = tk.Frame(root, padx=10)
        flips.pack(fill="x")
        tk.Label(flips, text="A joint goes the wrong way? Flip it:").pack(side="left")
        self.flip_vars = []
        for j in range(NJ - 1):
            var = tk.BooleanVar(root, value=drive.flip[j])
            tk.Checkbutton(flips, text=JOINTS[j], variable=var, command=self.click_flip).pack(side="left")
            self.flip_vars.append(var)

        tk.Label(root, anchor="w", padx=10, pady=8,
                 text="Hold the left mouse button on a pad and move the mouse. "
                      "Hold Shift as well for small moves.").pack(fill="x")

        for seq in ("<ButtonPress-2>", "<ButtonPress-3>"):       # right button (2 on a Mac)
            root.bind_all(seq, self.right_click)
        root.bind_all("<MouseWheel>", self.on_wheel)
        if sys.platform.startswith("linux"):
            root.bind_all("<Button-4>", lambda e: self.turn_wheel(1.0))
            root.bind_all("<Button-5>", lambda e: self.turn_wheel(-1.0))
        self.draw()

    # -- mouse on a pad
    def press(self, pad, e):
        self._last = (e.x, e.y)

    def motion(self, pad, e):
        if self._last is None:
            self._last = (e.x, e.y)
            return
        dx, dy = e.x - self._last[0], e.y - self._last[1]
        self._last = (e.x, e.y)
        fine = 0.25 if (getattr(e, "state", 0) or 0) & 0x0001 else 1.0      # Shift held
        self.drive.drag(pad, fine * dx / float(self.PAD), fine * dy / float(self.PAD))
        self.draw()

    def release(self, e=None):
        self._last = None

    # -- buttons, wheel
    def click(self, action):
        def run():
            action()
            self.draw()
        return run

    def click_grip(self):
        self.drive.grip()
        self.draw()

    def right_click(self, e=None):
        self.click_grip()

    def on_wheel(self, e):
        d = getattr(e, "delta", 0) or 0
        if d:
            self.turn_wheel(d / 120.0 if abs(d) >= 120 else (1.0 if d > 0 else -1.0))

    def turn_wheel(self, notches):
        self.drive.wheel(max(-3.0, min(3.0, notches)))
        self.draw()

    def click_power(self):
        d = self.drive
        if d.error:
            self.status.configure(text="Trying again ...", fg=self._ink)
            self.root.update_idletasks()
            d.recover()
        else:
            d.power(d.target is None)
        self.draw()

    def click_flip(self):
        self.drive.flip = [bool(v.get()) for v in self.flip_vars]
        self.drive.save()
        self.draw()

    # -- drawing
    def draw(self):
        d, P = self.drive, self.PAD
        on = d.target is not None and not d.error
        shown = d.target if on else d.actual
        for i, (c, ring, dot, note) in enumerate(self.pads):
            if on:
                for item, pose, r in ((ring, d.actual, 13), (dot, d.target, 8)):
                    right, down = d.spot(i, pose)
                    c.coords(item, right * P - r, down * P - r, right * P + r, down * P + r)
            for item in (ring, dot):
                c.itemconfigure(item, state="normal" if on else "hidden")
            c.itemconfigure(note, text="" if on else "servos are off")
            jx, jy = d.PADS[i]
            self.readouts[i].configure(text="%s %.1f      %s %.1f"
                                       % (JOINTS[jx], shown[jx], JOINTS[jy], shown[jy]))
        self.grip_button.configure(
            text="CLOSED\n\nclick to let go" if d.gripped else "OPEN\n\nclick to grip")
        self.grip_read.configure(text="gripper %.1f" % shown[NJ - 1])
        self.play_button.configure(text="Play %d" % len(d.waypoints) if d.waypoints else "Play")
        if d.error:
            self.power_button.configure(text="Try again")
            self.status.configure(text=d.error, fg="#b42318")
        elif d.target is None:
            self.power_button.configure(text="Switch servos ON")
            self.status.configure(fg=self._ink, text="The servos are off. Switching them on makes the "
                                  "arm snap to its start pose: keep hands and cables clear.")
        else:
            self.power_button.configure(text="Switch servos OFF")
            if d.playing:
                text = "Playing the remembered poses. Touch a pad to take over."
            else:
                text = "Connected: %s on %s." % (d.arm.profile["label"], d.arm.port)
            self.status.configure(text=text, fg=self._ink)

    # -- running
    def step(self):
        """One round: talk to the arm, redraw."""
        try:
            self.drive.speed = float(self.speed.get())
            self.drive.tick()
        except KeyboardInterrupt:
            raise
        except Exception as e:                   # a bug must not freeze the window silently
            self.drive.error = "Unexpected problem: %r" % (e,)
        self.draw()

    def _loop(self):
        self._timer = None
        if self.closed:
            return
        try:
            self.step()
        except KeyboardInterrupt:                # Ctrl+C in the console window
            self.interrupted = True
            self.close()
            return
        if not self.closed:
            self._timer = self.root.after(self.TICK_MS, self._loop)

    def run(self):
        self._timer = self.root.after(self.TICK_MS, self._loop)
        try:
            self.root.mainloop()
        except KeyboardInterrupt:
            self.interrupted = True
        self.close()
        if self.interrupted:
            raise KeyboardInterrupt

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self._timer is not None:          # or Tk complains about it after the window is gone
                self.root.after_cancel(self._timer)
        except Exception:
            pass
        self.drive.close()
        try:
            self.root.destroy()
        except Exception:
            pass


def cmd_mouse(arm, args):
    window = MouseWindow(arm)
    print("The mouse window is open. Close it when you are done.")
    window.run()


# ----------------------------------------------------------------------------- guided start

START_MENU = (
    ("1", "Test it: each joint moves a little, one at a time"),
    ("2", "Drive it with the mouse (opens a window)"),
    ("3", "Drive it from the keyboard"),
    ("4", "Demo moves"),
    ("5", "Drive it with the five knobs on the board"),
    ("6", "Home (every servo to 90)"),
    ("7", "Replay the remembered poses"),
    ("8", "Servos off (the arm goes limp)"),
    ("x", "Quit"),
)
NO_WORDS = ("x", "q", "n", "no", "quit", "exit")


def _prompt(text):
    """A typed line in lower case. 'x' when there is nobody to ask."""
    try:
        return input(text).strip().lower()
    except EOFError:
        return "x"


def _start_connect(args):
    """Find the arm, give it the firmware if it lacks it, connect. None when the person quits."""
    while True:
        try:
            if args.sim:
                return _open_arm(args)
            port, info = find_port(args.port)
            what = " (%s)" % info.description if info is not None and info.description else ""
            print("Found the arm's board on %s%s. Checking its firmware ..." % (port, what))
            try:
                arm = _open_arm(args, port)
            except NoFirmware:
                print()
                print("The board is not running the arm firmware (a new board, or another sketch).")
                print("Putting it on takes about 10 seconds and replaces the sketch on the board;")
                print("Adeept's own sketches can be put back later from the Arduino IDE.")
                if _prompt("Put the arm firmware on %s now?  Enter = yes, x = quit: " % port) in NO_WORDS:
                    return None
                print("Firmware v%s is running." % flash_board(port))
                continue
            if arm.firmware != FIRMWARE_VERSION:
                if _prompt("Update the board's firmware to v%d now?  Enter = yes, s = skip: "
                           % FIRMWARE_VERSION) not in NO_WORDS + ("s", "skip"):
                    arm.close()
                    print("Firmware v%s is running." % flash_board(port))
                    continue
            return arm
        except NoDriver as e:
            if not e.fixable:
                print("\n" + str(e) + "\n")
                if _prompt("Enter = try again, x = quit: ") in NO_WORDS:
                    return None
                continue
            print()
            print("Windows can see the arm's USB chip (it shows as \"%s\") but has no driver for it yet."
                  % (e.name or "USB2.0-Serial"))
            print("The driver comes from the chip maker (wch-ic.com, under 1 MB). Windows will ask for")
            print("permission to install it.")
            if _prompt("Install the driver now?  Enter = yes, x = quit: ") in NO_WORDS:
                return None
            try:
                install_driver()
                print("The driver is installed.")
            except ArmError as e2:
                print("\n" + str(e2) + "\n")
                if _prompt("Enter = try again, x = quit: ") in NO_WORDS:
                    return None
        except ArmError as e:
            print("\n" + str(e) + "\n")
            if _prompt("Enter = try again, x = quit: ") in NO_WORDS:
                return None


def _start_status(arm):
    print("Connected: %s on %s, firmware v%s." % (arm.profile["label"], arm.port, arm.firmware))
    volts = arm.battery_volts()
    if volts is None:
        print("The servos need the batteries in and the board's power switch ON.")
    elif volts < 1.0:
        print("Battery: not detected. The servos need the batteries in and the power switch ON.")
    else:
        print("Battery: %.1f V%s" % (volts, "  (low, charge it)" if volts < 6.6 else ""))


def _start_action(arm, choice):
    ns = argparse.Namespace
    if choice == "8":
        return cmd_relax(arm, ns())
    if choice == "2":                            # the window has its own servo switch
        return cmd_mouse(arm, ns())
    if choice == "7" and not os.path.exists(WAYPOINT_FILE):
        print("Nothing remembered yet. Use Remember pose in the mouse window, or space in 3 or 5.")
        return None
    if not arm.powered:
        print("The servos switch on now and the arm snaps to its start pose.")
        print("Keep hands and cables clear.")
        if _prompt("Enter = go, x = back: ") in NO_WORDS:
            return None
    if choice == "1":
        return cmd_wiggle(arm, ns(size=12.0))
    if choice == "3":
        return cmd_jog(arm, ns(step=4.0, jog_speed=80.0, out=WAYPOINT_FILE))
    if choice == "4":
        return cmd_demo(arm, ns())
    if choice == "5":
        return cmd_knobs(arm, ns(out=WAYPOINT_FILE))
    if choice == "6":
        return cmd_home(arm, ns(seconds=None))
    return cmd_play(arm, ns(file=WAYPOINT_FILE, seconds=None, pause=0.3, loops=1))


def _start_recover(arm):
    """After an error: get back in step with the board, or drop the connection."""
    try:
        arm.resync()
        return arm
    except ArmError:
        arm.close()
        return None


def cmd_start(args):
    print("Adeept arm")
    print("----------")
    arm = None
    try:
        while True:
            if arm is None:
                arm = _start_connect(args)
                if arm is None:
                    return
                _start_status(arm)
            print()
            print("What next?")
            for key, text in START_MENU:
                print("  %s  %s" % (key, text))
            choice = _prompt("Type a number, then Enter: ")
            if choice in NO_WORDS:
                if arm.powered:
                    print("The arm keeps holding its pose. (8 switches the servos off.)")
                return
            if choice not in ("1", "2", "3", "4", "5", "6", "7", "8"):
                continue
            print()
            try:
                _start_action(arm, choice)
            except KeyboardInterrupt:
                try:
                    arm.stop()
                    print("\nStopped. The arm is holding where it was.")
                except ArmError as e:
                    print("\n" + str(e))
                    arm = _start_recover(arm)
            except ArmError as e:
                print("\n" + str(e))
                arm = _start_recover(arm)
    finally:
        if arm is not None:
            arm.close()


EXAMPLES = """\
examples:
  py arm.py start                      the easy way: finds the arm, sets it up, shows a menu
  py arm.py flash                      once, puts the firmware on the board
  py arm.py check                      connect and report, nothing moves
  py arm.py wiggle                     each joint moves a little, to check the wiring
  py arm.py demo
  py arm.py home
  py arm.py move base=120 elbow=60     absolute angles
  py arm.py move shoulder=+10 -t 2     10 degrees further, taking 2 seconds
  py arm.py move 90 90 90 90 35        all five at once (- leaves a joint alone)
  py arm.py grip close
  py arm.py mouse                      mouse control in a window: drag to move, click to grip
  py arm.py jog                        keyboard control, space remembers poses
  py arm.py play                       replays the remembered poses
  py arm.py relax                      servos off
  py arm.py --sim demo                 no arm needed
"""


def build_parser():
    def common(p, top):
        d = (lambda v: v) if top else (lambda v: argparse.SUPPRESS)
        p.add_argument("--port", default=d(None), help="serial port, e.g. COM5 (default: find it)")
        p.add_argument("--board", default=d("auto"),
                       help="micro (micro-USB board), usbc (USB-C board) or auto (default)")
        p.add_argument("--sim", action="store_true", default=d(False), help="no hardware, pretend arm")
        p.add_argument("--speed", type=float, default=d(60.0),
                       help="degrees/second for moves that give no time (default 60)")
        p.add_argument("--pins", default=d(None), help="five servo pins if yours are wired differently")
        p.add_argument("--no-resume", action="store_true", default=d(False),
                       help="switch the servos on at home instead of the last pose")
        p.add_argument("--trace", action="store_true", default=d(False),
                       help="show every line sent to and from the board")

    parser = argparse.ArgumentParser(
        prog="arm.py", description="Move the Adeept 5-DOF robotic arm from Python over USB.",
        epilog=EXAMPLES, formatter_class=argparse.RawDescriptionHelpFormatter)
    common(parser, True)
    sub = parser.add_subparsers(dest="command", metavar="command")

    def add(name, func, text, needs_arm=True):
        p = sub.add_parser(name, help=text, description=text)
        common(p, False)
        p.set_defaults(func=func, needs_arm=needs_arm)
        return p

    add("start", cmd_start, "the easy way: finds the arm, sets it up, then shows a menu",
        needs_arm=False)
    add("ports", cmd_ports, "list the serial ports and say which one is the arm", needs_arm=False)
    add("driver", cmd_driver, "Windows: install the USB driver for the arm's board if it is missing",
        needs_arm=False)
    p = add("flash", cmd_flash, "put the control firmware on the arm's board", needs_arm=False)
    p.add_argument("--hex", help="a different firmware .hex file")
    add("check", cmd_check, "connect and report what is there, nothing moves")
    add("where", cmd_where, "print the current pose")
    p = add("home", cmd_home, "go to the home pose (every servo at 90)")
    p.add_argument("-t", "--seconds", type=float, help="how long the move takes")
    add("relax", cmd_relax, "switch the servos off, the arm goes limp")
    p = add("move", cmd_move, "move joints: base=120 elbow=+10, or five angles")
    p.add_argument("targets", nargs="+", help="joint=angle pairs, or five angles")
    p.add_argument("-t", "--seconds", type=float, help="how long the move takes")
    p = add("grip", cmd_grip, "open or close the gripper, or give an angle")
    p.add_argument("what", help="open, close, or an angle")
    p.add_argument("-t", "--seconds", type=float, help="how long the move takes")
    p = add("wiggle", cmd_wiggle, "move each joint a little, one at a time, to check the wiring")
    p.add_argument("--size", type=float, default=12.0, help="degrees each way (default 12)")
    add("demo", cmd_demo, "a short set of test moves around home")
    add("mouse", cmd_mouse, "drive the arm with the mouse, in a window")
    p = add("jog", cmd_jog, "drive the arm from the keyboard")
    p.add_argument("--step", type=float, default=4.0, help="degrees per key press (default 4)")
    p.add_argument("--jog-speed", type=float, default=80.0, help="degrees/second while a key is held")
    p.add_argument("--out", default=WAYPOINT_FILE, help="where remembered poses are saved")
    p = add("knobs", cmd_knobs, "let the five knobs on the board drive the arm")
    p.add_argument("--out", default=WAYPOINT_FILE, help="where remembered poses are saved")
    p = add("play", cmd_play, "replay remembered poses")
    p.add_argument("file", nargs="?", default=WAYPOINT_FILE, help="waypoint file (default waypoints.json)")
    p.add_argument("-t", "--seconds", type=float, help="seconds per move (default: by speed)")
    p.add_argument("--pause", type=float, default=0.3, help="pause at each pose (default 0.3 s)")
    p.add_argument("--loops", type=int, default=1, help="how many times to run through")
    return parser


def main(argv=None):
    logging.basicConfig(level=logging.WARNING, format="note: %(message)s")
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.command:
        parser.print_help()
        return 0
    arm = None
    try:
        if not args.needs_arm:
            args.func(args)
            return 0
        arm = _open_arm(args)
        args.func(arm, args)
        return 0
    except KeyboardInterrupt:
        if arm is not None:
            try:
                arm.stop()
                print("\nStopped. The arm is holding where it was.")
            except ArmError:
                pass
        return 130
    except ArmError as e:
        print("\n" + str(e), file=sys.stderr)
        return 1
    finally:
        if arm is not None:
            arm.close()


if __name__ == "__main__":
    sys.exit(main())
