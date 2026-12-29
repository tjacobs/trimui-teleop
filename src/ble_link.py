"""Bluetooth Low Energy transport for trimui-teleop using BlueZ CLI tools.

Zero extra Python dependencies: uses the TrimUI's built-in XR829 init script,
bluetoothctl for discovery, and gatttool -I for low-latency Write Without
Response control packets and telemetry notifications.
"""
import os
import re
import subprocess
import threading
import time

BLE_SERVICE_UUID = "6f9d0001-5b1e-4c52-9a3c-0d1e5f2b7a10"
BLE_CONTROL_UUID = "6f9d0002-5b1e-4c52-9a3c-0d1e5f2b7a10"
BLE_TELEMETRY_UUID = "6f9d0003-5b1e-4c52-9a3c-0d1e5f2b7a10"
BLE_TX_HZ = 30.0
BLE_TX_PERIOD = 1.0 / BLE_TX_HZ
KNOWN_NAMES = ("wheels", "robot-base")
BT_INIT_SCRIPT = "/etc/bluetooth/bt_init.sh_xr829"
ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]|\x01|\x02|\r")
MAC_RE = re.compile(r"([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})")
CHAR_RE = re.compile(r"char value handle = (0x[0-9a-fA-F]+), uuid = ([0-9a-fA-F-]+)")
NOTIFY_RE = re.compile(r"Notification handle = 0x[0-9a-fA-F]+ value:\s*([0-9a-fA-F ]+)")
_BT_INIT_LOCK = threading.Lock()
BLE_TELE_TIMEOUT_S = 3.0


def ble_available():
    """True on Linux handhelds that have gatttool and bluetoothctl installed."""
    return os.path.exists("/usr/bin/gatttool") and os.path.exists("/usr/bin/bluetoothctl")


def ensure_bluetooth(force_reset=False):
    """Bring up hci0 and bluetoothd on the TrimUI, recovering wedged XR829 UART."""
    if not ble_available():
        return False
    with _BT_INIT_LOCK:
        out = ""
        if not force_reset:
            try:
                out = subprocess.run(["hciconfig", "hci0"], capture_output=True, text=True, timeout=2).stdout
                if "UP RUNNING" in out:
                    return True
            except (OSError, subprocess.TimeoutExpired):
                out = ""
        need_reset = force_reset or ("INIT" in out) or ("hci0:" not in out)
        if not need_reset:
            try:
                up = subprocess.run(["hciconfig", "hci0", "up"], capture_output=True, timeout=4)
                need_reset = (up.returncode != 0)
            except (OSError, subprocess.TimeoutExpired):
                need_reset = True
        if need_reset and os.path.exists(BT_INIT_SCRIPT):
            try:
                subprocess.run(["killall", "-9", "hciattach"], capture_output=True, timeout=2)
                time.sleep(1.0)
                subprocess.run([BT_INIT_SCRIPT, "start"], capture_output=True, timeout=18)
                deadline = time.monotonic() + 16.0
                while time.monotonic() < deadline and not os.path.isdir("/sys/class/bluetooth/hci0"):
                    time.sleep(0.5)
                subprocess.run(["hciconfig", "hci0", "up"], capture_output=True, timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                pass
        try:
            out = subprocess.run(["hciconfig", "hci0"], capture_output=True, text=True, timeout=2).stdout
            return "UP RUNNING" in out
        except (OSError, subprocess.TimeoutExpired):
            return False


def scan_ble_robots(timeout=4.0):
    """Scan BLE peripherals and return list of (mac, name) matching known robot names."""
    if not ensure_bluetooth():
        return []
    found = {}
    script = f"scan on\n"
    try:
        proc = subprocess.Popen(["bluetoothctl"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True)
        proc.stdin.write(script)
        proc.stdin.flush()
        time.sleep(timeout)
        proc.stdin.write("devices\nscan off\nquit\n")
        proc.stdin.flush()
        out, _ = proc.communicate(timeout=4)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
        return []
    for raw in out.splitlines():
        line = ANSI_RE.sub("", raw).strip()
        if "Device " not in line:
            continue
        idx = line.find("Device ")
        rest = line[idx + 7:].strip()
        match = MAC_RE.match(rest)
        if not match:
            continue
        mac = match.group(1).upper()
        name = rest[len(mac):].strip()
        if name.lower() in KNOWN_NAMES:
            found[mac] = name
    return [(mac, name) for mac, name in found.items()]


def probe_handles(mac):
    """Query GATT characteristics on mac and return (ctrl_handle, tele_handle) hex strings."""
    out = ""
    for attempt in range(2):
        try:
            proc = subprocess.run(["gatttool", "-b", mac, "--characteristics"],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, timeout=6)
            out = proc.stdout or ""
        except (OSError, subprocess.TimeoutExpired):
            return None, None
        if attempt == 0 and ("Function not implemented" in out or "No route to host" in out):
            if ensure_bluetooth(force_reset=True):
                continue
        break
    ctrl_handle = tele_handle = None
    for line in out.splitlines():
        match = CHAR_RE.search(line)
        if not match:
            continue
        handle, uuid = match.group(1), match.group(2).lower()
        if uuid == BLE_CONTROL_UUID:
            ctrl_handle = handle
        elif uuid == BLE_TELEMETRY_UUID:
            tele_handle = handle
    return ctrl_handle, tele_handle


class BleLink:
    """Background BLE client speaking the link.ino control and telemetry protocol."""

    def __init__(self):
        self._lock = threading.Lock()
        self._proc = None
        self._stop = False
        self._connected = False
        self._mac = None
        self._name = None
        self._ctrl_handle = None
        self._tele_handle = None
        self._tele = {}
        self._last_tele = 0.0
        self._latest_cmd = None
        self._tx_seq = 0

    @property
    def connected(self):
        with self._lock:
            return self._connected

    @property
    def name(self):
        with self._lock:
            return self._name

    @property
    def mac(self):
        with self._lock:
            return self._mac

    def get_telemetry(self):
        """Return (telemetry_dict, is_alive) matching TeleRx.get() shape."""
        with self._lock:
            alive = self._connected and (time.monotonic() - self._last_tele < 1.5)
            return dict(self._tele), alive

    def connect(self, mac, name="wheels"):
        """Connect to a BLE robot peripheral and start its reader thread."""
        self.disconnect()
        if not ensure_bluetooth():
            return False
        ctrl_handle, tele_handle = probe_handles(mac)
        if not ctrl_handle:
            return False
        try:
            proc = subprocess.Popen(["gatttool", "-b", mac, "-I"],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True, bufsize=1)
        except OSError:
            return False
        with self._lock:
            self._proc = proc
            self._stop = False
            self._mac = mac
            self._name = name
            self._ctrl_handle = ctrl_handle
            self._tele_handle = tele_handle
            self._connected = False
            self._tele = {}
            self._last_tele = 0.0
        threading.Thread(target=self._read_loop, args=(proc,), daemon=True).start()
        try:
            proc.stdin.write("connect\n")
            proc.stdin.flush()
        except OSError:
            self.disconnect()
            return False
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self.connected:
                if tele_handle:
                    cccd = f"0x{int(tele_handle, 16) + 1:04x}"
                    self._write_line(f"char-write-req {cccd} 0100")
                threading.Thread(target=self._tx_loop, args=(proc,), daemon=True).start()
                return True
            if proc.poll() is not None:
                break
            time.sleep(0.1)
        self.disconnect()
        return False

    def disconnect(self):
        """Close any active gatttool session cleanly."""
        with self._lock:
            self._stop = True
            self._connected = False
            proc = self._proc
            self._proc = None
        if proc is not None:
            try:
                proc.stdin.write("disconnect\nquit\n")
                proc.stdin.flush()
            except Exception:
                pass
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def send_control(self, seq, fwd, strafe, turn, boost, estop):
        """Store latest control state for the steady 30 Hz BLE sender (immediate on e-stop)."""
        with self._lock:
            if not self._connected or not self._ctrl_handle:
                return False
            self._latest_cmd = (fwd, strafe, turn, boost, estop)
            handle = self._ctrl_handle
            if estop:
                self._tx_seq += 1
                tx_seq = self._tx_seq
            else:
                return True
        return self._write_control(handle, tx_seq, fwd, strafe, turn, boost, estop)

    def _write_control(self, handle, seq, fwd, strafe, turn, boost, estop):
        flags = (1 if boost else 0) | (2 if estop else 0)
        payload = f"{int(seq)},{int(round(fwd * 1000))},{int(round(strafe * 1000))},{int(round(turn * 1000))},{flags}"
        hex_payload = payload.encode("ascii").hex()
        return self._write_line(f"char-write-cmd {handle} {hex_payload}")

    def _tx_loop(self, proc):
        """Transmit latest control state at a steady 30 Hz and watch for silent drops."""
        next_tx = time.monotonic()
        while True:
            stale = False
            with self._lock:
                if self._stop or self._proc is not proc or not self._connected:
                    return
                if self._tele_handle and time.monotonic() - self._last_tele > BLE_TELE_TIMEOUT_S:
                    stale = True
                cmd = self._latest_cmd
                handle = self._ctrl_handle
                if not stale and cmd is not None and handle:
                    self._tx_seq += 1
                    tx_seq = self._tx_seq
                else:
                    tx_seq = None
            if stale:
                self.disconnect()
                return
            if tx_seq is not None:
                fwd, strafe, turn, boost, estop = cmd
                self._write_control(handle, tx_seq, fwd, strafe, turn, boost, estop)
            next_tx += BLE_TX_PERIOD
            now = time.monotonic()
            if next_tx < now:
                next_tx = now
            delay = next_tx - now
            if delay > 0.0:
                time.sleep(delay)

    def _write_line(self, line):
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                self._connected = False
                return False
            try:
                proc.stdin.write(line + "\n")
                proc.stdin.flush()
                return True
            except OSError:
                self._connected = False
                return False

    def _read_loop(self, proc):
        try:
            for raw in proc.stdout:
                line = ANSI_RE.sub("", raw).strip()
                if not line:
                    continue
                if "Connection successful" in line:
                    with self._lock:
                        self._connected = True
                        self._last_tele = time.monotonic()
                elif "Disconnected" in line or "connect error" in line.lower():
                    with self._lock:
                        self._connected = False
                    break
                match = NOTIFY_RE.search(line)
                if match:
                    try:
                        text = bytes.fromhex(match.group(1).replace(" ", "")).decode("ascii", errors="ignore").strip()
                        parts = text.split(",")
                        if len(parts) >= 3:
                            tele = {
                                "mode": parts[0],
                                "speed": float(parts[1]),
                                "ack_seq": int(parts[2]),
                            }
                            if len(parts) >= 5:
                                tele["batt"] = int(parts[3])
                                tele["volts"] = float(parts[4])
                            with self._lock:
                                self._tele = tele
                                self._last_tele = time.monotonic()
                    except (ValueError, IndexError):
                        pass
        finally:
            with self._lock:
                if self._proc is proc:
                    self._connected = False
            try:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                    proc.wait(timeout=0.5)
                except Exception:
                    pass
