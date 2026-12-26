from flask import Flask, abort, jsonify, redirect, render_template, request, send_file
from werkzeug.middleware.proxy_fix import ProxyFix
from flask_socketio import SocketIO
import json
import logging
import os
import signal
import subprocess
import threading
import time
import math
import re
import fcntl
import struct
import ctypes
import gc
from app_icons import find_app_icon

try:
    _LIBC = ctypes.CDLL("libc.so.6")
except Exception:
    _LIBC = None


def _trim_heap():
    gc.collect()
    if _LIBC is not None:
        try:
            _LIBC.malloc_trim(0)
        except Exception:
            pass

# Suppress verbose per-request access logs from Werkzeug to prevent stdio stream saturation
logging.getLogger('werkzeug').setLevel(logging.WARNING)

app = Flask(__name__)
app.config['TEMPLATES_AUTO_RELOAD'] = True # Force Flask to bypass template caching
app.wsgi_app = ProxyFix(app.wsgi_app, x_for=1, x_proto=1, x_host=1, x_prefix=1)

# Initialize SocketIO for real-time background telemetry
socketio = SocketIO(app, async_mode='threading')

# Radio front-end CLI (quadrf-fpga) and the Wi-Fi provisioning helper
# (quadrf-network), both overridable for development runs.
SDR_CLI = os.environ.get("QUADRF_JTAG", "/usr/bin/quadrf-jtag")
WIFI_CLI = os.environ.get("QUADRF_APPLY_WIFI", "/usr/sbin/quadrf-apply-wifi")
AP_CLI = os.environ.get("QUADRF_APPLY_AP", "/usr/sbin/quadrf-apply-ap")
HOSTNAME_CLI = os.environ.get("QUADRF_APPLY_HOSTNAME", "/usr/sbin/quadrf-apply-hostname")
HOTSPOT_CLI = os.environ.get("QUADRF_HOTSPOT", "/usr/sbin/quadrf-hotspot")
APP_CLI = os.environ.get("QUADRF_APP", "/usr/sbin/quadrf-app")
UNLOCK_CLI = os.environ.get("QUADRF_TX_UNLOCK", "/usr/sbin/quadrf-tx-unlock")
CALLSIGN_CLI = os.environ.get("QUADRF_APPLY_CALLSIGN", "/usr/sbin/quadrf-apply-callsign")
UPDATE_CLI = os.environ.get("QUADRF_UPDATE", "/usr/sbin/quadrf-update")
CONF_PATH = os.environ.get("QUADRF_CONF", "/etc/quadrf/quadrf.conf")
WPA_CONF = os.environ.get("QUADRF_WPA_CONF", "/etc/wpa_supplicant/wpa_supplicant.conf")
TX_FULL_POWER_PATH = os.environ.get("QUADRF_TX_FULL_POWER", "/var/lib/quadrf/tx_full_power")
TX_GAIN_LOCKED_MAX = 40


def tx_full_power_unlocked():
    return os.path.exists(TX_FULL_POWER_PATH)


def load_quadrf_conf(path=CONF_PATH):
    conf = {}
    try:
        with open(path, encoding="utf-8") as f:
            for raw in f:
                line = raw.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                value = value.strip()
                if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
                    value = value[1:-1]
                conf[key.strip()] = value
    except FileNotFoundError:
        pass
    return conf


ETH_DIRECT = "10.55.1.1"
USB_DIRECT = "10.55.0.1"
AP_DEFAULT = "192.168.44.1"


def _carrier(iface):
    try:
        with open(f"/sys/class/net/{iface}/carrier", encoding="ascii") as fh:
            return fh.read().strip() == "1"
    except OSError:
        return False


def _iface_v4():
    addrs = {}
    try:
        proc = subprocess.run(
            ["ip", "-4", "-o", "addr", "show", "scope", "global"],
            capture_output=True, text=True, timeout=1,
        )
    except (OSError, subprocess.TimeoutExpired):
        return addrs
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) < 4 or parts[2] != "inet":
            continue
        iface = parts[1]
        addr = parts[3].split("/", 1)[0]
        addrs.setdefault(iface, []).append(addr)
    return addrs


def _normalize_ip(addr):
    if not addr:
        return ""
    addr = addr.strip().strip("[]")
    if addr.lower().startswith("::ffff:"):
        addr = addr[7:]
    return addr.split("%", 1)[0]


def _via_header():
    return _normalize_ip(request.headers.get("X-QuadRF-Via", ""))


def get_network_status(via_addr=None):
    """Path-up from addresses/carrier, plus which path accepted this request."""
    conf = load_quadrf_conf()
    ap_addr = conf.get("QUADRF_AP_ADDRESS", AP_DEFAULT) or AP_DEFAULT
    addrs = _iface_v4()
    eth = addrs.get("eth0", [])
    wlan = addrs.get("wlan0", [])
    usb = addrs.get("usb0", [])
    eth_lan_addrs = [a for a in eth if a != ETH_DIRECT]
    wlan_sta_addrs = [a for a in wlan if a != ap_addr]

    eth_carrier = _carrier("eth0")
    paths = {
        "eth_lan": {
            "up": eth_carrier and bool(eth_lan_addrs),
            "addr": eth_lan_addrs[0] if eth_lan_addrs else None,
        },
        "eth_direct": {
            "up": eth_carrier and ETH_DIRECT in eth,
            "addr": ETH_DIRECT if ETH_DIRECT in eth else None,
        },
        "wifi_sta": {
            "up": bool(wlan_sta_addrs),
            "addr": wlan_sta_addrs[0] if wlan_sta_addrs else None,
        },
        "wifi_ap": {
            "up": ap_addr in wlan,
            "addr": ap_addr if ap_addr in wlan else None,
        },
        "usb": {
            "up": USB_DIRECT in usb,
            "addr": USB_DIRECT if USB_DIRECT in usb else None,
        },
    }

    via = None
    via_addr = _normalize_ip(via_addr)
    if via_addr:
        if via_addr == ETH_DIRECT:
            via = "eth_direct"
        elif via_addr == USB_DIRECT:
            via = "usb"
        elif via_addr == ap_addr:
            via = "wifi_ap"
        elif via_addr in eth_lan_addrs:
            via = "eth_lan"
        elif via_addr in wlan_sta_addrs:
            via = "wifi_sta"

    mode = wifi_mode_from_conf(conf)
    fallback = wifi_fallback_from_conf(conf)
    hostname = (conf.get("QUADRF_HOSTNAME") or "quadrf").strip() or "quadrf"
    callsign = (conf.get("CALLSIGN") or conf.get("QUADRF_CALLSIGN") or "NOCALL").strip() or "NOCALL"
    return {
        "paths": paths,
        "via": via,
        "wifi_mode": mode,
        "wifi_fallback": fallback,
        "wifi_sta_ssid": wifi_sta_ssid(),
        "wifi_fallback_active": mode == "sta" and paths["wifi_ap"]["up"],
        "hostname": hostname,
        "hostname_lock": hostname_lock_from_conf(conf),
        "callsign": callsign,
    }


HOSTNAME_RE = re.compile(r"^[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?$")
CALLSIGN_RE = re.compile(r"^[A-Z0-9/-]{1,16}$")


def hostname_lock_from_conf(conf=None):
    conf = conf if conf is not None else load_quadrf_conf()
    value = (conf.get("QUADRF_HOSTNAME_LOCK") or "no").strip().lower()
    return value in ("yes", "true", "1")


def valid_hostname(name):
    return bool(name) and HOSTNAME_RE.fullmatch(name) is not None


def wifi_mode_from_conf(conf=None):
    conf = conf if conf is not None else load_quadrf_conf()
    mode = (conf.get("QUADRF_WIFI_MODE") or "sta").strip().lower()
    return mode if mode in ("sta", "ap", "off") else "sta"


def wifi_fallback_from_conf(conf=None):
    conf = conf if conf is not None else load_quadrf_conf()
    value = (conf.get("QUADRF_WIFI_FALLBACK") or "yes").strip().lower()
    return value not in ("no", "false", "0")


def wifi_sta_ssid(path=None):
    try:
        with open(path or WPA_CONF, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        return None
    quoted = re.search(r'^\s*ssid="([^"]*)"', text, re.M)
    raw = quoted.group(1) if quoted else None
    if raw is None:
        bare = re.search(r"^\s*ssid=(\S+)", text, re.M)
        raw = bare.group(1) if bare else None
    if not raw or raw.lower() == "none":
        return None
    return raw


def has_saved_station():
    return bool(wifi_sta_ssid())


def run_sudo(cmd, timeout=30, kill_on_timeout=True):
    proc = subprocess.Popen(
        ["sudo", "-n", *cmd],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        start_new_session=True,
    )
    try:
        stdout, stderr = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        if not kill_on_timeout:
            # Hostname apply reloads nginx first, then keeps going. Killing it
            # leaves mDNS on the new name and nginx on the old one (404).
            return subprocess.CompletedProcess(proc.args, 0, "", "still running")
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait()
        raise
    return subprocess.CompletedProcess(proc.args, proc.returncode, stdout, stderr)


def app_cli(*args):
    return run_sudo([APP_CLI, *args], timeout=60)


def parse_cli_json(proc):
    try:
        return json.loads(proc.stdout or "")
    except json.JSONDecodeError:
        return None

CSI_IOC_JTAG_REG_READ = 0xc0064313

def _read_csi_reg(fd, addr, buf):
    buf[0] = addr
    try:
        fcntl.ioctl(fd, CSI_IOC_JTAG_REG_READ, buf)
        return struct.unpack("<BxHH", buf)[1]
    except OSError:
        return None

def _autosteer_telemetry_loop():
    """Lightweight 20 Hz phase telemetry worker for auto steer."""
    buf = bytearray(6)
    last_val_2a = None
    last_val_2b = None
    last_autosteer = False

    while True:
        try:
            dev_path = "/dev/csi_stream0"
            if not os.path.exists(dev_path):
                time.sleep(2.0)
                continue

            fd = os.open(dev_path, os.O_RDWR | os.O_CLOEXEC)
            try:
                while True:
                    val_2e = _read_csi_reg(fd, 0x2E, buf)
                    is_autosteer = bool(val_2e is not None and (val_2e & 0x01))

                    if not is_autosteer:
                        last_autosteer = False
                        last_val_2a = None
                        last_val_2b = None
                        time.sleep(0.5)
                        continue

                    val_2a = _read_csi_reg(fd, 0x2A, buf)
                    val_2b = _read_csi_reg(fd, 0x2B, buf)

                    if val_2a is not None and val_2b is not None:
                        if val_2a != last_val_2a or val_2b != last_val_2b or not last_autosteer:
                            last_val_2a = val_2a
                            last_val_2b = val_2b
                            last_autosteer = True

                            p1 = round(((val_2a >> 8) & 0xFF) * 360.0 / 256.0, 1)
                            p2 = round((val_2a & 0xFF) * 360.0 / 256.0, 1)
                            p3 = round(((val_2b >> 8) & 0xFF) * 360.0 / 256.0, 1)
                            p4 = round((val_2b & 0xFF) * 360.0 / 256.0, 1)

                            with _SDR_STATUS_LOCK:
                                if _SDR_STATUS_CACHE:
                                    _SDR_STATUS_CACHE['rx_p1'] = p1
                                    _SDR_STATUS_CACHE['rx_p2'] = p2
                                    _SDR_STATUS_CACHE['rx_p3'] = p3
                                    _SDR_STATUS_CACHE['rx_p4'] = p4

                            socketio.emit('sdr_telemetry', {'rx_phases': [p1, p2, p3, p4]})

                    time.sleep(0.05)
            finally:
                os.close(fd)
        except Exception:
            time.sleep(1.0)

threading.Thread(target=_autosteer_telemetry_loop, daemon=True).start()

_SDR_STATUS_LOCK = threading.Lock()
_SDR_STATUS_CACHE = {}
_SDR_STATUS_CACHE_TIME = 0.0
_SDR_STATUS_CACHE_TTL = 0.25


def _parse_pll_locked(line):
    parts = line.split(":", 1)
    return len(parts) == 2 and parts[1].strip().upper() == "LOCKED"


def get_sdr_status(force=False):
    """Runs the CLI status commands and parses the output fault-tolerantly."""
    global _SDR_STATUS_CACHE, _SDR_STATUS_CACHE_TIME
    now = time.monotonic()
    if not force and _SDR_STATUS_CACHE and (now - _SDR_STATUS_CACHE_TIME < _SDR_STATUS_CACHE_TTL):
        return dict(_SDR_STATUS_CACHE)

    with _SDR_STATUS_LOCK:
        now = time.monotonic()
        if not force and _SDR_STATUS_CACHE and (now - _SDR_STATUS_CACHE_TIME < _SDR_STATUS_CACHE_TTL):
            return dict(_SDR_STATUS_CACHE)

        state = {}
        try:
            rx_proc = subprocess.run([SDR_CLI, "--status", "rx"], capture_output=True, text=True, timeout=2.0)
            
            # Keep track of these independently so their print order doesn't matter
            rx_interleave_on = False
            rx_tone_on = False

            if rx_proc.returncode == 0:
                for line in rx_proc.stdout.split('\n'):
                    line = line.strip()
                    if line.startswith("- PLL Lock:"):
                        state['rx_pll_locked'] = _parse_pll_locked(line)
                    elif line.startswith("- LO Frequency:"): 
                        try: state['rx_freq'] = float(line.split(':', 1)[1].replace('MHz','').strip())
                        except ValueError: pass
                    elif line.startswith("- Gain:"): 
                        try: state['rx_gain'] = float(line.split(':', 1)[1].replace('dB','').strip())
                        except ValueError: pass
                    elif line.startswith("- Digital Bandwidth (k):"): 
                        parts = line.split(':', 1)
                        if len(parts) > 1 and "Disabled" not in parts[1]:
                            try: state['rx_bw_k'] = int(parts[1].split('(')[0].strip())
                            except ValueError: pass
                    elif line.startswith("- AGC:"): 
                        state['rx_agc'] = "Enabled" in line
                        if state['rx_agc'] and "Setpoint:" in line:
                            match = re.search(r'Setpoint:\s*(\d+)', line)
                            if match:
                                thr = float(match.group(1))
                                state['rx_gain_dbfs'] = round(20.0 * math.log10(thr / 180.0), 1) if thr > 0 else -40.0
                    elif line.startswith("- Interleaved Mode:"): 
                        rx_interleave_on = "ON" in line
                    elif line.startswith("- Antennas enabled:"):
                        parts = line.split(':', 1)
                        if len(parts) > 1:
                            ants = parts[1].strip()
                            state['rx_ant1'] = '1' in ants
                            state['rx_ant2'] = '2' in ants
                            state['rx_ant3'] = '3' in ants
                            state['rx_ant4'] = '4' in ants
                    elif line.startswith("- Auto Steer:"):
                        state['rx_auto_steer'] = "ON" in line
                    elif line.startswith("- Polarization:"):
                        state['rx_pol'] = "rhcp" if "RHCP" in line.upper() else "lhcp"
                    elif line.startswith("- Test Tone:"):
                        rx_tone_on = "ON" in line
                        state['rx_tone_en'] = rx_tone_on
                    elif line.startswith("- Tone Freq:"):
                        try: state['rx_tone_freq'] = float(line.split(':', 1)[1].replace('MHz','').strip())
                        except ValueError: pass
                    elif line.startswith("- Phases:"):
                        try:
                            parts = line.split(':', 1)[1].split(',')
                            state['rx_p1'] = float(parts[0].strip())
                            state['rx_p2'] = float(parts[1].strip())
                            state['rx_p3'] = float(parts[2].strip())
                            state['rx_p4'] = float(parts[3].strip())
                        except Exception: pass

            # Resolve the Rx dropdown state definitively at the end
            if rx_tone_on:
                state['rx_antenna_mode'] = "test"
            else:
                state['rx_antenna_mode'] = "4" if rx_interleave_on else "1"

            tx_proc = subprocess.run([SDR_CLI, "--status", "tx"], capture_output=True, text=True, timeout=2.0)
            if tx_proc.returncode == 0:
                for line in tx_proc.stdout.split('\n'):
                    line = line.strip()
                    if line.startswith("- PLL Lock:"):
                        state['tx_pll_locked'] = _parse_pll_locked(line)
                    elif line.startswith("- Tx is"): 
                        state['tx_on'] = "ON" in line
                    elif line.startswith("- LO Frequency:"): 
                        try: state['tx_freq'] = float(line.split(':', 1)[1].replace('MHz','').strip())
                        except ValueError: pass
                    elif line.startswith("- Gain:"): 
                        try: state['tx_gain'] = float(line.split(':', 1)[1].replace('dB','').strip())
                        except ValueError: pass
                    elif line.startswith("- Antennas enabled:"):
                        parts = line.split(':', 1)
                        if len(parts) > 1:
                            ants = parts[1].strip()
                            state['tx_ant1'] = '1' in ants
                            state['tx_ant2'] = '2' in ants
                            state['tx_ant3'] = '3' in ants
                            state['tx_ant4'] = '4' in ants
                    elif line.startswith("- Tx follow Rx:"):
                        state['tx_follow_rx'] = "ON" in line
                    elif line.startswith("- Test Tone:"):
                        state['tx_tone_en'] = "ON" in line
                    elif line.startswith("- Tone Freq:"):
                        try: state['tx_tone_freq'] = float(line.split(':', 1)[1].replace('MHz','').strip())
                        except ValueError: pass
                    elif line.startswith("- Phases:"):
                        try:
                            parts = line.split(':', 1)[1].split(',')
                            state['tx_p1'] = float(parts[0].strip())
                            state['tx_p2'] = float(parts[1].strip())
                            state['tx_p3'] = float(parts[2].strip())
                            state['tx_p4'] = float(parts[3].strip())
                        except Exception: pass

            state['tx_full_power'] = tx_full_power_unlocked()
            _SDR_STATUS_CACHE = dict(state)
            _SDR_STATUS_CACHE_TIME = time.monotonic()
        except Exception:
            state['tx_full_power'] = tx_full_power_unlocked()
            if _SDR_STATUS_CACHE:
                return dict(_SDR_STATUS_CACHE)

    return state

@app.route('/', methods=['GET'])
def index():
    conf = load_quadrf_conf()
    hostname = conf.get('QUADRF_HOSTNAME', 'quadrf')
    callsign = (conf.get('CALLSIGN') or conf.get('QUADRF_CALLSIGN') or 'NOCALL').strip() or 'NOCALL'
    net = get_network_status(_via_header())
    html = render_template(
        'index.html',
        ap_ssid=conf.get('QUADRF_AP_SSID', 'QuadRF'),
        callsign=callsign,
        desktop_host=f"{hostname}d.local",
        hostname=hostname,
        hostname_lock=net["hostname_lock"],
        net_paths=net["paths"],
        net_via=net["via"],
        wifi_mode=net["wifi_mode"],
        wifi_fallback=net["wifi_fallback"],
        wifi_sta_ssid=net["wifi_sta_ssid"] or '',
        wifi_fallback_active=net["wifi_fallback_active"],
    )
    _trim_heap()
    return html

@app.route('/split')
def split():
    hostname = load_quadrf_conf().get('QUADRF_HOSTNAME', 'quadrf')
    raw_host = request.host or ''
    host_only = raw_host.split(':')[0]
    port = raw_host.split(':')[1] if ':' in raw_host else ''
    desktop_names = {
        f"{hostname}d.local",
        f"{hostname}-desktop.local",
        f"desktop.{hostname}.local",
    }
    if host_only.lower() in {n.lower() for n in desktop_names} or port == '6080':
        return render_template('split.html')
    scheme = request.headers.get('X-Forwarded-Proto') or request.scheme or 'http'
    return redirect(f"{scheme}://{hostname}d.local/split", code=302)

@app.route('/api/status', methods=['GET'])
def get_status():
    state = get_sdr_status()
    state.update(get_network_status(_via_header()))
    return jsonify(state)


def _json_body():
    return request.get_json(silent=True) or {}


def _cli_error(proc, fallback):
    return (proc.stderr or proc.stdout or fallback).strip()


@app.route('/api/network/mode', methods=['POST'])
def network_mode():
    mode = (_json_body().get("mode") or "").strip().lower()
    if mode not in ("sta", "ap", "off"):
        return jsonify({"status": "error", "message": "mode must be sta, ap, or off"}), 400
    if mode == "sta" and not has_saved_station():
        return jsonify({
            "status": "error",
            "need_config": True,
            "message": "Save a network first.",
        }), 400
    try:
        proc = run_sudo([HOTSPOT_CLI, mode], timeout=40)
    except subprocess.TimeoutExpired:
        return jsonify({"status": "error", "message": "Wi-Fi switch timed out"}), 500
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "Wi-Fi switch failed")}), 500
    return jsonify({"status": "ok", **get_network_status(_via_header())})


@app.route('/api/network/fallback', methods=['POST'])
def network_fallback():
    enabled = _json_body().get("enabled")
    if not isinstance(enabled, bool):
        return jsonify({"status": "error", "message": "enabled must be true or false"}), 400
    proc = run_sudo([HOTSPOT_CLI, "fallback", "yes" if enabled else "no"])
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "failed to set fallback")}), 500
    return jsonify({"status": "ok", **get_network_status(_via_header())})


@app.route('/api/network/station', methods=['POST'])
def network_station():
    body = _json_body()
    ssid = (body.get("ssid") or "").strip()
    password = body.get("password") or ""
    if not ssid:
        return jsonify({"status": "error", "message": "SSID is required"}), 400
    proc = run_sudo([WIFI_CLI, ssid, password] if password else [WIFI_CLI, ssid])
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "failed to save client network")}), 500
    return jsonify({"status": "ok", **get_network_status(_via_header())})


@app.route('/api/network/hotspot', methods=['POST'])
def network_hotspot():
    body = _json_body()
    ssid = (body.get("ssid") or "").strip()
    password = body.get("password") or ""
    if not ssid:
        return jsonify({"status": "error", "message": "Hotspot SSID is required"}), 400
    proc = run_sudo([AP_CLI, ssid, password] if password else [AP_CLI, ssid])
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "failed to save hotspot")}), 500
    return jsonify({"status": "ok", **get_network_status(_via_header())})


@app.route('/api/network/hostname', methods=['POST'])
def network_hostname():
    body = _json_body()
    if "lock" in body:
        if not isinstance(body["lock"], bool):
            return jsonify({"status": "error", "message": "lock must be true or false"}), 400
        proc = run_sudo([HOSTNAME_CLI, "lock", "yes" if body["lock"] else "no"])
        if proc.returncode != 0:
            return jsonify({"status": "error", "message": _cli_error(proc, "failed to set name lock")}), 500
        return jsonify({"status": "ok", **get_network_status(_via_header())})
    name = (body.get("name") or "").strip().lower()
    if name:
        if not valid_hostname(name):
            return jsonify({
                "status": "error",
                "message": "name must be a hostname label (letters, digits, hyphen)",
            }), 400
        try:
            proc = run_sudo([HOSTNAME_CLI, "set", name], timeout=90, kill_on_timeout=False)
        except subprocess.TimeoutExpired:
            return jsonify({"status": "ok", **get_network_status(_via_header())})
        if proc.returncode != 0:
            return jsonify({"status": "error", "message": _cli_error(proc, "failed to set hostname")}), 500
        return jsonify({"status": "ok", **get_network_status(_via_header())})
    if body.get("reset"):
        try:
            proc = run_sudo([HOSTNAME_CLI, "reset"], timeout=90, kill_on_timeout=False)
        except subprocess.TimeoutExpired:
            return jsonify({"status": "ok", **get_network_status(_via_header())})
        if proc.returncode != 0:
            return jsonify({"status": "error", "message": _cli_error(proc, "failed to reset hostname")}), 500
        return jsonify({"status": "ok", **get_network_status(_via_header())})
    return jsonify({"status": "error", "message": "lock, name, or reset required"}), 400


@app.route('/api/callsign', methods=['POST'])
@app.route('/api/system/callsign', methods=['POST'])
def system_callsign():
    body = _json_body()
    callsign = (body.get("callsign") or "").strip().upper()
    if not callsign:
        return jsonify({"status": "error", "message": "callsign required"}), 400
    if not CALLSIGN_RE.match(callsign):
        return jsonify({"status": "error", "message": "callsign must be 1-16 characters (letters, digits, -, /)"}), 400
    proc = run_sudo([CALLSIGN_CLI, callsign])
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "failed to set callsign")}), 500
    return jsonify({"status": "ok", **get_network_status(_via_header())})


def _run_update_cli(args, timeout=60, default_err="update command failed"):
    try:
        proc = run_sudo([UPDATE_CLI] + args + ["--json"], timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"status": "error", "message": "update request timed out"}, 500
    try:
        payload = json.loads((proc.stdout or "").strip())
    except Exception:
        payload = None
    if proc.returncode != 0:
        msg = (payload or {}).get("message") or _cli_error(proc, default_err)
        return {"status": "error", "message": msg}, 500
    return payload or {"status": "ok"}, 200


@app.route('/api/system/update/channel', methods=['POST'])
def system_update_channel():
    body = _json_body()
    channel = (body.get("channel") or "").strip().lower()
    if channel not in ("stable", "beta"):
        return jsonify({"status": "error", "message": "channel must be 'stable' or 'beta'"}), 400
    payload, code = _run_update_cli(
        ["--set-channel", channel],
        timeout=15,
        default_err="failed to change update channel",
    )
    return jsonify(payload), code


@app.route('/api/system/update/check', methods=['POST'])
def system_update_check():
    payload, code = _run_update_cli(["--check"], timeout=60, default_err="failed to check for updates")
    return jsonify(payload), code


@app.route('/api/system/update/apply', methods=['POST'])
def system_update_apply():
    body = _json_body()
    args = ["--apply-bg"]
    if body.get("downgrade"):
        args.append("--downgrade")
    payload, code = _run_update_cli(args, timeout=15, default_err="failed to start update")
    return jsonify(payload), code


@app.route('/api/system/update/status', methods=['GET'])
def system_update_status():
    payload, code = _run_update_cli(["--status"], timeout=10, default_err="failed to read update status")
    return jsonify(payload), code


def broadcast_full_status(force=False):
    """Fetches the latest state and pushes it to all connected WebSocket clients."""
    state = get_sdr_status(force=force)
    socketio.emit('sdr_status', state)

def broadcast_app_state():
    proc = app_cli("status")
    payload = parse_cli_json(proc)
    if payload is None:
        payload = {"status": "error", "apps": [], "message": (proc.stderr or proc.stdout or "").strip()}
    socketio.emit("app_state", payload)
    return payload, proc

def requested_app_id():
    if request.is_json and request.json:
        value = request.json.get("app")
        if value:
            return str(value)
    return request.args.get("app", "").strip()


def requested_client_id():
    if request.is_json and request.json:
        value = request.json.get("client")
        if value:
            return str(value)[:64]
    return (request.args.get("client") or "").strip()[:64]


# Browser tabs for web-open apps register here. Last client gone -> stop
# after a short grace so a refresh can re-attach. A watchdog also prunes
# stale entries; pagehide beacons are best-effort and often never arrive.
# 75s stale accommodates Chromium background-tab timer clamping (~60s)
# while still releasing CSI soon after an ungracefully abandoned tab.
ATTACH_APPS = frozenset({"ar", "phasegaze", "mimo", "data"})
WEB_CLIENTS = {}
WEB_DETACHED = {}
WEB_SEEN = set()
WEB_STOP_TIMER = {}
WEB_LOCK = threading.Lock()
APP_ACTION_LOCK = threading.Lock()
WEB_STOP_GRACE = 1.5
WEB_DETACH_IGNORE_SEC = 0.5
WEB_STALE_SEC = 120.0
# Explicit Stop from the drawer. Without this an already-open tab would
# resurrect the app on its next attach.
WEB_SUPPRESS = set()
WEB_AUTOSTART = set()


def _web_clients(app_id):
    return WEB_CLIENTS.setdefault(app_id, {})


def _prune_web_clients(app_id, now=None):
    now = now if now is not None else time.time()
    clients = WEB_CLIENTS.get(app_id, {})
    for key, seen in list(clients.items()):
        if now - seen > WEB_STALE_SEC:
            clients.pop(key, None)
    detached = WEB_DETACHED.get(app_id, {})
    for key, ts in list(detached.items()):
        if now - ts > WEB_DETACH_IGNORE_SEC:
            detached.pop(key, None)


def _cancel_web_stop(app_id):
    timer = WEB_STOP_TIMER.pop(app_id, None)
    if timer is not None:
        timer.cancel()


def _stop_web_if_idle(app_id):
    with WEB_LOCK:
        _prune_web_clients(app_id)
        if WEB_CLIENTS.get(app_id):
            return
        WEB_SEEN.discard(app_id)
        _cancel_web_stop(app_id)
    with APP_ACTION_LOCK:
        with WEB_LOCK:
            if WEB_CLIENTS.get(app_id):
                return
        proc = app_cli("stop", app_id)
    payload = parse_cli_json(proc)
    if payload:
        socketio.emit("app_state", payload)
    else:
        broadcast_app_state()


def _schedule_web_stop(app_id, reset=True):
    if reset:
        _cancel_web_stop(app_id)
    elif app_id in WEB_STOP_TIMER:
        return

    timer = threading.Timer(WEB_STOP_GRACE, _stop_web_if_idle, args=(app_id,))
    timer.daemon = True
    WEB_STOP_TIMER[app_id] = timer
    timer.start()


def _web_app_running(app_id):
    payload = parse_cli_json(app_cli("status"))
    for entry in (payload or {}).get("apps") or []:
        if entry.get("id") == app_id:
            return bool(entry.get("running"))
    return False


def _web_autostart(app_id):
    """A fresh tab on a web-open app is the launch. Covers reloads that
    outran the stop grace, bookmarks, and the HTTP -> HTTPS hop."""
    try:
        with APP_ACTION_LOCK:
            if _web_app_running(app_id):
                return
            with WEB_LOCK:
                if app_id in WEB_SUPPRESS:
                    return
            proc = app_cli("start", app_id)
            payload = parse_cli_json(proc)
        if payload:
            socketio.emit("app_state", payload)
        else:
            broadcast_app_state()
    finally:
        with WEB_LOCK:
            WEB_AUTOSTART.discard(app_id)


def _web_watchdog_loop():
    while True:
        time.sleep(1.0)
        idle = []
        with WEB_LOCK:
            for app_id in list(WEB_SEEN):
                _prune_web_clients(app_id)
                if not WEB_CLIENTS.get(app_id):
                    idle.append(app_id)
        for app_id in idle:
            _schedule_web_stop(app_id, reset=False)


def _socket_client_count():
    try:
        eio = getattr(socketio.server, "eio", None)
        sockets = getattr(eio, "sockets", None) if eio is not None else None
        if sockets is not None:
            return len(sockets)
    except Exception:
        pass
    return 0


def _app_open_path(app_id):
    proc = app_cli("status")
    payload = parse_cli_json(proc)
    if not payload:
        return ""
    for entry in payload.get("apps") or []:
        if entry.get("id") == app_id:
            return entry.get("open") or ""
    return ""


def _clear_web_clients(app_id):
    with WEB_LOCK:
        WEB_CLIENTS.pop(app_id, None)
        WEB_DETACHED.pop(app_id, None)
        WEB_SEEN.discard(app_id)
        _cancel_web_stop(app_id)


threading.Thread(target=_web_watchdog_loop, name="web-app-watchdog", daemon=True).start()


@app.route('/api/apps', methods=['GET'])
def apps_status():
    proc = app_cli("status")
    payload = parse_cli_json(proc)
    if payload is None:
        return jsonify({"status": "error", "message": (proc.stderr or proc.stdout or "app status failed").strip()}), 500
    return jsonify(payload)


@app.route('/api/apps/icon/<icon>', methods=['GET'])
def app_icon(icon):
    path = find_app_icon(icon)
    if path is None:
        abort(404)
    response = send_file(path, conditional=True)
    response.cache_control.public = True
    response.cache_control.max_age = 86400
    return response


@app.route('/api/apps/start', methods=['POST'])
def apps_start():
    app_id = requested_app_id()
    if not app_id:
        return jsonify({"status": "error", "message": "app is required"}), 400
    with WEB_LOCK:
        WEB_SUPPRESS.discard(app_id)
        WEB_AUTOSTART.add(app_id)
    try:
        with APP_ACTION_LOCK:
            proc = app_cli("start", app_id)
        payload = parse_cli_json(proc)
        if proc.returncode != 0:
            return jsonify({"status": "error", "message": (proc.stderr or proc.stdout or "start failed").strip()}), 500
        if payload:
            socketio.emit("app_state", payload)
            return jsonify(payload)
        payload, _ = broadcast_app_state()
        return jsonify(payload)
    finally:
        with WEB_LOCK:
            WEB_AUTOSTART.discard(app_id)

@app.route('/api/apps/attach', methods=['POST'])
def apps_attach():
    app_id = requested_app_id() or "ar"
    if app_id not in ATTACH_APPS:
        return jsonify({"status": "error", "message": "attach is only used by web-open apps"}), 400
    client = requested_client_id() or "anon"
    now = time.time()
    with WEB_LOCK:
        # Ignore late-arriving in-flight attach requests that raced with an
        # explicit pagehide/beforeunload detach from the same tab UUID.
        detached_ts = WEB_DETACHED.get(app_id, {}).get(client)
        if detached_ts is not None and now - detached_ts < WEB_DETACH_IGNORE_SEC:
            return jsonify({"status": "ignored"})
        WEB_DETACHED.get(app_id, {}).pop(client, None)
        # Only a client we have not seen before triggers the running check;
        # the 1 Hz keepalive must not spawn an `app status` every second.
        start = (client not in WEB_CLIENTS.get(app_id, {})
                 and app_id not in WEB_AUTOSTART)
        if start:
            WEB_AUTOSTART.add(app_id)
        WEB_SEEN.add(app_id)
        _web_clients(app_id)[client] = now
        _cancel_web_stop(app_id)
    if start:
        threading.Thread(target=_web_autostart, args=(app_id,),
                         name="web-app-autostart", daemon=True).start()
    return jsonify({"status": "ok"})


@app.route('/api/apps/detach', methods=['POST'])
def apps_detach():
    app_id = requested_app_id() or "ar"
    if app_id not in ATTACH_APPS:
        return jsonify({"status": "error", "message": "detach is only used by web-open apps"}), 400
    client = requested_client_id()
    now = time.time()
    with WEB_LOCK:
        if client:
            _web_clients(app_id).pop(client, None)
            WEB_DETACHED.setdefault(app_id, {})[client] = now
        _prune_web_clients(app_id, now)
        if not WEB_CLIENTS.get(app_id):
            _schedule_web_stop(app_id)
    return jsonify({"status": "ok"})


@app.route('/api/apps/open', methods=['POST'])
def apps_open():
    app_id = requested_app_id()
    if not app_id:
        return jsonify({"status": "error", "message": "app is required"}), 400
    open_path = _app_open_path(app_id)
    if not open_path or open_path in ("desktop", "browser"):
        return jsonify({"status": "error", "message": "no web open path"}), 400
    listeners = _socket_client_count()
    if listeners:
        socketio.emit("open_app", {"app": app_id, "open": open_path})
    return jsonify({"status": "ok", "open": open_path, "opened": bool(listeners)})


@app.route('/api/apps/stop', methods=['POST'])
def apps_stop():
    app_id = requested_app_id()
    if not app_id:
        return jsonify({"status": "error", "message": "app is required"}), 400
    if app_id in ATTACH_APPS:
        _clear_web_clients(app_id)
        with WEB_LOCK:
            WEB_SUPPRESS.add(app_id)
    with APP_ACTION_LOCK:
        proc = app_cli("stop", app_id)
    payload = parse_cli_json(proc)
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": (proc.stderr or proc.stdout or "stop failed").strip()}), 500
    if payload:
        socketio.emit("app_state", payload)
        return jsonify(payload)
    payload, _ = broadcast_app_state()
    return jsonify(payload)

@app.route('/api/control', methods=['POST'])
def control_sdr():
    data = request.json
    control_type = data.get('type')
    value = data.get('value')
    
    cmd = [SDR_CLI]

    try:
        # --- RECEIVE (Rx) COMMANDS ---
        if control_type == 'rx_reset':
            cmd.extend(["--rx", "off"])
        elif control_type == 'rx_freq':
            cmd.extend(["--rx", f"freq={float(value)}"])            
        elif control_type == 'rx_gain':
            cmd.extend(["--rx", f"gain={int(float(value))}"])
        elif control_type == 'rx_agc':
            cmd.extend(["--rx", f"agc={float(value)}"])
        elif control_type == 'rx_pol':
            cmd.extend(["--rx", f"pol={value}"])
        elif control_type == 'rx_bw':
            cmd.extend(["--rx", f"bw={float(value)}"])
        elif control_type == 'rx_antenna_mode':
            if str(value) == "4":
                cmd.extend(["--rx", "antennas=15,interleave=1,tone_en=0"])
            elif str(value) == "1":
                cmd.extend(["--rx", "interleave=0,tone_en=0"])
            elif str(value) == "test":
                cmd.extend(["--rx", "interleave=0,tone_en=1"])
        elif control_type == 'rx_ant_enables':
            mask = 0
            if value.get('a1'): mask |= 1
            if value.get('a2'): mask |= 2
            if value.get('a3'): mask |= 4
            if value.get('a4'): mask |= 8
            cmd.extend(["--rx", f"antennas={mask}"])
        elif control_type == 'rx_auto_steer':
            cmd.extend(["--rx", f"autosteer={1 if value else 0}"])
        elif control_type == 'rx_tone':
            cmd.extend(["--rx", f"tone_freq={float(value)}"])
        elif control_type == 'rx_phases':
            cmd.extend(["--rx", f"p1={float(value['p1']):.1f},p2={float(value['p2']):.1f},p3={float(value['p3']):.1f},p4={float(value['p4']):.1f}"])

        # --- TRANSMIT (Tx) COMMANDS ---
        elif control_type == 'tx_reset':
            cmd.extend(["--tx", "off"])
        elif control_type == 'tx_follow_rx':
            cmd.extend(["--tx", f"tx_follow_rx={1 if value else 0}"])
        elif control_type == 'tx_on_off':
            if isinstance(value, dict):
                on = bool(value.get('on'))
                mask = 0
                if value.get('a1'): mask |= 1
                if value.get('a2'): mask |= 2
                if value.get('a3'): mask |= 4
                if value.get('a4'): mask |= 8
            else:
                on = bool(value)
                mask = 15
            if on:
                cmd.extend(["--tx", f"antennas={mask}"])
            else:
                cmd.extend(["--tx", "off"])
        elif control_type == 'tx_freq':
            cmd.extend(["--tx", f"freq={float(value)}"])            
        elif control_type == 'tx_gain':
            gain = int(float(value))
            if not tx_full_power_unlocked() and gain > TX_GAIN_LOCKED_MAX:
                return jsonify({
                    "status": "tx_limited",
                    "message": "TX gain limited until the lawful-use notice is accepted.",
                    "tx_full_power": False,
                    "max": TX_GAIN_LOCKED_MAX,
                }), 403
            cmd.extend(["--tx", f"gain={gain}"])
        elif control_type == 'tx_ant_enables':
            mask = 0
            if value.get('a1'): mask |= 1
            if value.get('a2'): mask |= 2
            if value.get('a3'): mask |= 4
            if value.get('a4'): mask |= 8
            cmd.extend(["--tx", f"antennas={mask}"])
        elif control_type == 'tx_mode':
            if str(value) == "test":
                cmd.extend(["--tx", "tone_en=1"])
            else:
                cmd.extend(["--tx", "tone_en=0"])
        elif control_type == 'tx_tone':
            cmd.extend(["--tx", f"tone_freq={float(value)}"])
        elif control_type == 'tx_phases':
            cmd.extend(["--tx", f"p1={float(value['p1']):.1f},p2={float(value['p2']):.1f},p3={float(value['p3']):.1f},p4={float(value['p4']):.1f}"])

        result = subprocess.run(cmd, check=True, text=True, capture_output=True, timeout=5.0)
        
        def delayed_broadcast():
            time.sleep(0.05)
            broadcast_full_status(force=True)
        threading.Thread(target=delayed_broadcast, daemon=True).start()
        
        return jsonify({"status": "success", "executed": " ".join(cmd), "output": result.stdout})

    except subprocess.CalledProcessError as e:
        return jsonify({"status": "error", "message": e.stderr}), 500
    except Exception as e:
        return jsonify({"status": "error", "message": str(e)}), 500


@app.route('/api/tx_unlock', methods=['POST'])
def tx_unlock():
    proc = run_sudo([UNLOCK_CLI])
    if proc.returncode != 0:
        return jsonify({"status": "error", "message": _cli_error(proc, "failed to unlock TX")}), 500
    return jsonify({"status": "ok", "tx_full_power": True})


if __name__ == '__main__':
    _trim_heap()
    socketio.run(app, host='0.0.0.0', port=8080, allow_unsafe_werkzeug=True)
