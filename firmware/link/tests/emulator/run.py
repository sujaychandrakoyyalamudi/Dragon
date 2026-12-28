"""The real firmware, without its radio, in Espressif's emulator (QEMU).

    . $IDF_PATH/export.sh
    cd firmware/link/tests/emulator
    idf.py -B build -DSDKCONFIG=build/sdkconfig \\
           -DSDKCONFIG_DEFAULTS="../../esp/sdkconfig.defaults;sdkconfig.emulator" build
    python run.py build                 # --qemu PATH if qemu-system-xtensa is not in the PATH

Needs pymavlink. This program sits at the other end of two serial ports: console and flight
controller. It shows that start-up, tasks, console, settings in flash and the data path through
ESP-IDF's serial driver work together in the program that runs on the chip. It says nothing about
Bluetooth, Wi-Fi and USB (not in this build), about the sensors (none are connected here, so they
must be reported as missing until "ring off"; the emulator does not connect the LiDAR's serial port)
or about speed.
"""
import argparse
import collections
import pathlib
import re
import selectors
import socket
import subprocess
import sys
import tempfile
import time

from pymavlink.dialects.v20 import ardupilotmega as ml

PROMPT = "dragon>"


class Board:
    """The emulated board and the two things connected to it."""

    def __init__(self, qemu, flash, directory):
        names = ("console", "fc")
        args = [qemu, "-machine", "esp32s3", "-nographic", "-monitor", "none", "-nic", "none",
                "-drive", f"file={flash},if=mtd,format=raw",
                # The emulator can fall behind real time on a busy computer.
                "-global", "driver=timer.esp32s3.timg,property=wdt_disable,value=true"]
        for name in names:
            args += ["-chardev", f"socket,id={name},path={directory}/{name},server=on,wait=off",
                     "-serial", f"chardev:{name}"]
        self.process = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.PIPE)
        self.ports = {}
        self.select = selectors.DefaultSelector()
        for name in names:
            s = socket.socket(socket.AF_UNIX)
            until = time.monotonic() + 20
            while True:
                try:
                    s.connect(f"{directory}/{name}")
                    break
                except OSError:
                    if self.process.poll() is not None or time.monotonic() > until:
                        raise SystemExit(f"the emulator did not start: {self.process.stderr.read().decode()}")
                    time.sleep(0.1)
            s.setblocking(False)
            self.ports[name] = s
            self.select.register(s, selectors.EVENT_READ, name)
        self.text = ""
        self.fc = ml.MAVLink(None, srcSystem=1, srcComponent=1)     # we are the flight controller
        self.fc.robust_parsing = True
        self.frames = []                                            # (time, message) from the bridge
        self.armed = False
        self.talk = True                                            # send the flight controller's telemetry
        self.beat = self.attitude = 0.0

    def send(self, name, data):
        until = time.monotonic() + 5
        while data and time.monotonic() < until:    # an emulator that hangs takes nothing any more
            try:
                data = data[self.ports[name].send(data):]
            except BlockingIOError:
                time.sleep(0.002)

    def run(self, seconds, until=None):
        """Lets time pass; ends early when until() is true. Returns until()'s last value."""
        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and until()):
            now = time.monotonic()
            if self.talk and now >= self.beat:
                self.beat = now + 1
                mode = 81 | (128 if self.armed else 0)
                self.send("fc", self.fc.heartbeat_encode(2, 3, mode, 4, 4 if self.armed else 3).pack(self.fc))
            if self.talk and now >= self.attitude:
                self.attitude = now + 0.04
                self.send("fc", self.fc.attitude_encode(int(now * 1000) & 0xFFFFFFFF, 0, 0, 0, 0, 0, 0).pack(self.fc))
            for key, _ in self.select.select(0.005):
                data = key.fileobj.recv(65536)
                if not data:
                    raise SystemExit("the emulator ended: " + self.process.stderr.read().decode())
                if key.data == "console":
                    self.text += data.decode("utf-8", "replace")
                elif key.data == "fc":
                    self.frames += [(now, m) for m in self.fc.parse_buffer(data) or ()]
        return until() if until else None

    def command(self, line, seconds=10):
        """Types a line on the console; returns what the board answers."""
        self.text = ""
        self.send("console", line.encode() + b"\r")
        # The line is echoed first, with the prompt in front of it; the answer ends with a new prompt.
        self.run(seconds, lambda: "\n" in self.text and self.text.rstrip().endswith(PROMPT))
        text = re.sub(r"\x1b\[[0-9;?]*[A-Za-z]", "", self.text).replace("\r", "")
        return text.split("\n", 1)[-1].rsplit(PROMPT, 1)[0]

    def wait_prompt(self, seconds=60):
        self.text = ""
        return self.run(seconds, lambda: PROMPT in self.text)

    def seen(self, kind, since):
        return [(t, m) for t, m in self.frames if t >= since and m.get_type() == kind]

    def stop(self):
        self.process.kill()
        self.process.wait()


checks = failures = 0


def check(ok, what):
    global checks, failures
    checks += 1
    failures += not ok
    print(("ok    " if ok else "FAILED ") + what, flush=True)


def find(pattern, text):
    m = re.search(pattern, text)
    return m.group(1) if m else None


def status_after(board, seconds):
    """What `status` says once the board has been running for so long."""
    until = time.monotonic() + 4 * seconds
    while True:
        text = board.command("status")
        h, m, s = map(int, re.search(r"running for (\d+):(\d+):(\d+)", text).groups())
        if h * 3600 + m * 60 + s >= seconds or time.monotonic() > until:
            return text
        board.run(1)


def tests(board):
    start = time.monotonic()
    board.talk = False
    check(board.wait_prompt(), "starts and shows its prompt")
    print(f"      prompt after {time.monotonic() - start:.1f} s")
    for line in re.findall(r"^[EW] \(.*", board.text.replace("\r", ""), re.M):
        print("      " + line)

    # alone on the line: the heartbeat, and no obstacle messages while its sensors are missing
    t = time.monotonic()
    board.run(5.2)
    beats = board.seen("HEARTBEAT", t)
    check(4 <= len(beats) <= 6, f"sends its heartbeat every second ({len(beats)} in 5 s)")
    check(all((m.get_srcSystem(), m.get_srcComponent()) == (1, 196) for _, m in board.frames),
          "every frame carries the ids 1, 196")
    check(not board.seen("OBSTACLE_DISTANCE_3D", t), "sends no obstacle messages: its seven sensors are missing")

    # a flight controller appears
    t = time.monotonic()
    board.talk = True
    board.run(5, lambda: board.seen("STATUSTEXT", t))
    texts = [m.text for _, m in board.seen("STATUSTEXT", t)]
    check(any("Dragon Link" in s and "started" in s for s in texts), f"introduces itself: {texts}")
    board.run(3)
    status = board.command("status")
    print("      " + status.strip().replace("\n", "\n      "))
    check(int(find(r"mavlink (\d+)", status) or 0) > 10, "passes telemetry on to the phone")
    text = board.command("help")
    check("ranging rate" in text and "bonds clear" in text, "help lists the commands")
    key = board.command("passkey").strip()
    check(re.fullmatch(r"\d{6}", key) is not None, "has a six-digit passkey")
    ranging = board.command("ranging")
    print("      " + ranging.strip().replace("\n", "\n      "))

    # a drone without the ring: its seven sensors are missing only until the board is told
    check("automatic" in board.command("lidar"), "a new board expects its LiDAR")
    text = status_after(board, 31)
    check("FAULT 1:" in text and "0 of 7 work" in text, "reports the missing sensors after half a minute")
    check("ok" in board.command("ring off"), "takes \"ring off\"")
    text = board.command("status")
    check(find(r"FAULT (\d+)", text) == "11" and "no ring fitted" in text, "then misses only the LiDAR")

    # settings survive a restart
    check("ok" in board.command("lidar stl27l"), "takes new settings")
    check("saving" in board.command("save"), "stores them")
    board.run(1)

    board.talk = False      # the emulator hangs if its serial ports get data during a restart
    board.run(0.5)
    t = time.monotonic()
    board.send("console", b"restart\r")
    check(board.wait_prompt(), "restarts on command")
    board.talk = True
    board.run(3)
    texts = [m.text for _, m in board.seen("STATUSTEXT", t)]
    check(any("restart command" in s for s in texts), f"says why it started: {texts}")
    check(board.command("passkey").strip() == key, "still has the same passkey")
    settings = board.command("lidar")
    print("      " + settings.strip().replace("\n", "\n      "))
    check("STL-27L" in settings.upper(), "still has the settings")
    check("not fitted" in board.command("ring"), "still knows that it has no ring")
    check("ok" in board.command("lidar off"), "takes \"lidar off\"")
    board.run(0.5)
    text = status_after(board, 31)
    print("      " + text.strip().replace("\n", "\n      "))
    check("FAULT" not in text and "no ring fitted" in text, "reports no fault for sensors that it does not have")
    ranging = board.command("ranging")
    print("      " + ranging.strip().replace("\n", "\n      "))
    check("bus: 0 failed" in ranging and "waiting" not in ranging, "and does not look for them on the bus")

    # armed: nothing that stops the program for long
    board.armed = True
    board.run(1.5)
    check("refused" in board.command("restart"), "refuses to restart while armed")
    check("refused" in board.command("bonds clear"), "refuses to forget phones while armed")
    board.armed = False
    board.run(1.5)
    print("      " + board.command("memory").strip().replace("\n", "\n      "))
    board.run(5)
    kinds = collections.Counter(m.get_type() for _, m in board.frames)
    print("      frames from the bridge: " + ", ".join(f"{n} {k}" for k, n in kinds.most_common()))


def flash_image(build, size=8 << 20):
    """What the flash chip holds after `idf.py flash`."""
    image = bytearray(b"\xff" * size)
    for line in (build / "flash_args").read_text().splitlines():
        m = re.fullmatch(r"(0x[0-9a-f]+) (\S+)", line)
        if m:
            data = (build / m.group(2)).read_bytes()
            at = int(m.group(1), 16)
            image[at:at + len(data)] = data
    return image


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("build", type=pathlib.Path, help="the build directory")
    p.add_argument("--qemu", default="qemu-system-xtensa")
    args = p.parse_args()
    with tempfile.TemporaryDirectory(prefix="dl-emu-") as directory:
        flash = pathlib.Path(directory, "flash.bin")
        flash.write_bytes(flash_image(args.build))
        board = Board(args.qemu, flash, directory)
        try:
            tests(board)
        finally:
            board.stop()
    print(f"emulator: {checks} checks, {failures} failed")
    return failures > 0


if __name__ == "__main__":
    sys.exit(main())
