# Copyright (C) 2008-2022 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Upload new .data/.log pairs from the logs folder to a log database server.

The server is the Paparazzi logbook from https://github.com/tudelft/paparazzi_log_parsing
(webui); the same protocol is used by its standalone upload_logs.py script.
It must accept an API key as "Authorization: Bearer <key>" and provide GET /api/me,
POST /api/logs/check, POST /api/upload-reservations and POST /api/upload.
Uploads only run while no session is running in the Paparazzi Center. Logs recorded
during a session of this Paparazzi Center are uploaded when the session stops, logs
extracted from an SD card right after extraction; other logs (e.g. from a server
started elsewhere) only after they were unchanged for QUIET_TIME, or right away when
selected and uploaded with "Upload selected".
Logs without a flight (no ROTORCRAFT_STATUS ap_in_flight, no BAT or NAVIGATION flight_time, the messages the
logbook detects flights with) are skipped, unless uploaded with Upload in On this computer.
So are logs recorded during a session of this Paparazzi Center which ran the simulator or the log file player
(a replay logs the old flight again); these sessions are remembered in the state file.
Uploaded, skipped, rejected and ignored ("Don't upload") pairs are remembered in
$PAPARAZZI_HOME/var/log_upload_state.json so they are not hashed or sent again.
The tab has these views:
- Flights: the flights of the ground station and SD logs (one row when both have it) with their logs, videos,
  transcript and audio on the server, as chips; Complete uploads what is missing, the logs first (flight_media.py).
  A line above them says what waits for you: an SD card to extract (SD logs tab), transcripts to review.
- On this computer: every log, video and audio file, filtered on not uploaded (with why: waiting, skipped, no
  flight) or on the log server (to delete and free space); upload, transcribe or delete the selected files
  (video_upload.py, audio_upload.py, cleanup.py).
- Settings: the server, what is uploaded automatically (transcripts right away or after their review), the
  clean up, the transcription and the margin; the line at the top says what is automatic and opens them.
The activity bar at the bottom shows the log upload state or the running task with its progress, and opens the
History of what was uploaded, skipped, deleted or failed.
"""
import base64
import hashlib
import http.client
import json
import os
import re
import threading
import time
import uuid
from urllib.parse import unquote, urlsplit
from urllib.request import getproxies, proxy_bypass
from PyQt5 import QtCore
from PyQt5.QtCore import QRectF
from PyQt5.QtGui import QBrush, QColor, QDesktopServices, QPainter
from PyQt5.QtWidgets import (QWidget, QTableWidgetItem, QHeaderView, QMessageBox, QStyledItemDelegate, QStyle,
                             QStyleOptionViewItem, QButtonGroup, QComboBox)
import utils
from generated.ui_log_upload import Ui_LogUpload

LOGS_DIR = os.path.join(utils.PAPARAZZI_HOME, "var", "logs")
STATE_FILE = os.path.join(utils.PAPARAZZI_HOME, "var", "log_upload_state.json")
CHUNK = 1 << 20
QUIET_TIME = 60 * 60            # seconds without changes before a log from outside a session is complete
RETRY_INTERVAL = 60 * 60        # seconds between automatic runs, to retry when the server was not reachable
SESSION_STOP_DELAY = 5          # seconds after a session stopped before uploading its logs
HISTORY_SIZE = 200
CLEANUP_DAYS = (7, 14, 30, 90, 180, 365)     # the choices of Clean up: files older than
SIM_PROGRAMS = ("Simulator", "Log File Player")    # programs which make a session's logs not real flights
SIM_SESSIONS_SIZE = 200
STATE_COLORS = {"Ready": "#2e7d32", "Failed": "#c62828"}    # other states in grey
STATE_GREY = "#757575"
WAIT_COLOR = "#b45309"            # not uploaded yet
BUSY_COLOR = "#1d4ed8"          # a flight's transcript being transcribed
TRANSCRIBING_RE = re.compile(r"Transcription: (\S+) (\d+)%$")     # the progress of the transcription of a file
ACTIVITY_STYLE = ("#activity_frame { background: #1f2937; border-radius: 6px; }"
                  "#activity_frame QLabel { color: #f3f4f6; }"
                  "#activity_frame QProgressBar { background: #374151; border: 0; border-radius: 3px;"
                  " max-height: 8px; }"
                  "#activity_frame QProgressBar::chunk { background: #60a5fa; border-radius: 3px; }")
NOTICE_STYLE = "#notice_frame { background: #fff7e6; border: 1px solid #f3d9a8; border-radius: 6px; }"
LOCAL_FILTERS = ("Not uploaded", "On the log server", "All")
CAPACITY_WAIT = 60 * 60         # seconds to wait for server capacity before retrying in a later run
RETRY_STATUS = (401, 403, 408, 409, 429)    # HTTP errors on upload which are not about the log itself


class HTTPError(RuntimeError):
    def __init__(self, status, message, retry_after=None):
        RuntimeError.__init__(self, f"HTTP {status}: {message}")
        self.status = status
        self.detail = message
        self.retry_after = retry_after


class Paused(Exception):
    """A session started while waiting for the server."""


class Client:
    def __init__(self, server, key, timeout=600):
        u = urlsplit(server if "//" in server else "//" + server, scheme="https")
        self.https = u.scheme == "https"
        self.host, self.port = u.hostname, u.port or (443 if self.https else 80)
        self.prefix = u.path.rstrip("/")
        self.key, self.timeout = key, timeout
        self.proxy = self.find_proxy()

    def find_proxy(self):
        """The proxy from the https_proxy or http_proxy environment variables (honouring no_proxy),
        as (host, port, headers) or None. Credentials in the proxy URL are sent as Basic auth."""
        url = getproxies().get("https" if self.https else "http")
        if not url or proxy_bypass(self.host):
            return None
        p = urlsplit(url if "//" in url else "//" + url, scheme="http")
        if p.scheme != "http" or not p.hostname:
            return None     # only plain HTTP proxies are supported by http.client
        headers = {}
        if p.username is not None:
            creds = f"{unquote(p.username)}:{unquote(p.password or '')}".encode()
            headers["Proxy-Authorization"] = "Basic " + base64.b64encode(creds).decode()
        return p.hostname, p.port or 80, headers

    def request(self, method, path, body=None, headers=None, timeout=None):
        timeout = timeout or self.timeout
        headers = {"Authorization": f"Bearer {self.key}", **(headers or {})}
        target = self.prefix + path
        if self.proxy is None:
            conn_class = http.client.HTTPSConnection if self.https else http.client.HTTPConnection
            c = conn_class(self.host, self.port, timeout=timeout)
        elif self.https:
            # CONNECT tunnel through the proxy, TLS (and its certificate check) is still with the server
            proxy_host, proxy_port, proxy_headers = self.proxy
            c = http.client.HTTPSConnection(proxy_host, proxy_port, timeout=timeout)
            c.set_tunnel(self.host, self.port, headers=proxy_headers)
        else:
            # plain HTTP: send the absolute URL to the proxy
            proxy_host, proxy_port, proxy_headers = self.proxy
            c = http.client.HTTPConnection(proxy_host, proxy_port, timeout=timeout)
            target = f"http://{self.host}:{self.port}{target}"
            headers = {**proxy_headers, **headers}
        try:
            c.request(method, target, body=body, headers=headers)
            r = c.getresponse()
            raw = r.read()
            retry_after = r.getheader("Retry-After")
        finally:
            c.close()
        try:
            data = json.loads(raw)
        except ValueError:
            data = {"error": raw[:200].decode("utf-8", "replace")}
        if r.status >= 400 or not isinstance(data, dict):
            raise HTTPError(r.status, data.get('error', data) if isinstance(data, dict) else data, retry_after)
        return data

    def check(self, hashes):
        body = json.dumps({"sha256": hashes}).encode()
        return self.request("POST", "/api/logs/check", body, {"Content-Type": "application/json"})["known"]

    def reserve(self, size, cancel=None, report=print):
        """Reserve room in the server's shared upload budget for size bytes, like upload_logs.py --bulk,
        so a large backlog does not overload the server. Waits while the server is busy."""
        token = uuid.uuid4().hex
        body = json.dumps({"token": token, "size_bytes": size}).encode()
        started = time.monotonic()
        while True:
            try:
                self.request("POST", "/api/upload-reservations", body, {"Content-Type": "application/json"})
                return token
            except HTTPError as e:
                if e.status != 429 or time.monotonic() - started > CAPACITY_WAIT:
                    raise
                try:
                    delay = min(max(float(e.retry_after), 5), 60)
                except (TypeError, ValueError):
                    delay = 5
                report("Log upload: waiting for server capacity...")
                if cancel is not None and cancel.wait(delay):
                    raise Paused()
                if cancel is None:
                    time.sleep(delay)

    def upload(self, files, reservation=None):
        """files: list of (name, path). The files are streamed, not loaded in memory."""
        boundary = uuid.uuid4().hex
        parts = [f'--{boundary}\r\nContent-Disposition: form-data; name="names"\r\n\r\n{name}\r\n'.encode()
                 for name, _ in files]
        for name, path in files:
            parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="files"; '
                         f'filename="{os.path.basename(path)}"\r\n'
                         'Content-Type: application/octet-stream\r\n\r\n'.encode())
            parts.append(path)
            parts.append(b"\r\n")
        parts.append(f"--{boundary}--\r\n".encode())
        length = sum(len(p) if isinstance(p, bytes) else os.path.getsize(p) for p in parts)

        def body():
            for p in parts:
                if isinstance(p, bytes):
                    yield p
                else:
                    with open(p, "rb") as f:
                        while block := f.read(CHUNK):
                            yield block

        headers = {"Content-Type": f"multipart/form-data; boundary={boundary}", "Content-Length": str(length)}
        if reservation:
            headers["X-Bulk-Reservation"] = reservation
        return self.request("POST", "/api/upload", body(), headers)


def resolve_key(value):
    """The API key setting is either the key itself or the path of a file holding it (starting with / or ~),
    so the key does not have to be stored in the settings. The file is read on every run."""
    if not value.startswith(("/", "~")):
        return value
    with open(os.path.expanduser(value)) as f:
        return f.read().strip()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while block := f.read(CHUNK):
            h.update(block)
    return h.hexdigest()


def find_pairs(root):
    """Yield (relative name, data path, log path, data stat, log stat) for every .data/.log pair below root."""
    for folder, _, files in os.walk(root):
        names = set(files)
        for f in sorted(files):
            stem, ext = os.path.splitext(f)
            if ext != ".data" or stem + ".log" not in names:
                continue
            data, log = os.path.join(folder, f), os.path.join(folder, stem + ".log")
            try:
                yield os.path.relpath(data, root), data, log, os.stat(data), os.stat(log)
            except OSError:
                continue


def is_complete(data, sig, data_stat, log_stat, sessions, finished, now):
    """A pair is complete when it was recorded during a finished session of this Paparazzi Center
    (the server writes the .log at start and the .data until it stops), when it was extracted from
    an SD card or selected for upload (data path in finished, while its signature is unchanged when
    one was given), or when it was not changed for QUIET_TIME."""
    path = os.path.realpath(data)
    if path in finished and finished[path] in (None, sig):
        return True
    last_change = max(data_stat.st_mtime, log_stat.st_mtime)
    if now - last_change >= QUIET_TIME:
        return True
    return recorded_in(data_stat, log_stat, sessions)


def recorded_in(data_stat, log_stat, sessions):
    """Whether the pair was recorded during one of the sessions [(start, stop)]: the server writes the
    .log at start and the .data until it stops."""
    last_change = max(data_stat.st_mtime, log_stat.st_mtime)
    return any(start <= log_stat.st_mtime and last_change <= stop for start, stop in sessions)


# Messages and fields the logbook detects flights with: in flight while the field is not 0
FLIGHT_FIELDS = {"ROTORCRAFT_STATUS": "ap_in_flight", "NAVIGATION": "flight_time", "BAT": "flight_time"}


def flight_fields(log):
    """{message name (bytes): token index of its in-flight field in a .data line} from the telemetry
    class in the .log header. Like the logbook, BAT is not used when NAVIGATION has the flight time.
    The header is searched as text: it is not always valid XML (e.g. && in flight plan conditions)."""
    with open(log, encoding="utf-8", errors="replace") as f:
        header = f.read()
    telemetry = re.search(r'<msg_class\b[^>]*\bname="telemetry"[^>]*>(.*?)</msg_class>', header, re.I | re.S)
    found = {}
    for msg in re.finditer(r'<message\b[^>]*\bname="([^"]+)"[^>]*>(.*?)</message>',
                           telemetry.group(1) if telemetry else "", re.I | re.S):
        if msg.group(1) not in FLIGHT_FIELDS:
            continue
        names = re.findall(r'<field\b[^>]*\bname="([^"]+)"', msg.group(2), re.I)
        if FLIGHT_FIELDS[msg.group(1)] in names:
            found[msg.group(1).encode()] = 3 + names.index(FLIGHT_FIELDS[msg.group(1)])  # after time, ac_id, name
    if b"NAVIGATION" in found:
        found.pop(b"BAT", None)
    return found


def has_flight(data, log):
    """True when the log has a flight, False when it has none, None when the .log does not tell how to
    find out (then it is uploaded)."""
    try:
        fields = flight_fields(log)
    except OSError:
        return None
    if not fields:
        return None
    with open(data, "rb") as f:
        for line in f:
            parts = line.split()
            if len(parts) > 3 and parts[2] in fields:
                i = fields[parts[2]]
                try:
                    if i < len(parts) and float(parts[i]) != 0:
                        return True
                except ValueError:
                    pass
    return False


STATE_LOCK = threading.Lock()   # the state file is changed by the upload thread and the tab


def load_state():
    try:
        with open(STATE_FILE) as f:
            state = json.load(f)
    except (OSError, ValueError):
        state = None
    if not isinstance(state, dict) or not isinstance(state.get("servers"), dict):
        state = {"servers": {}, "history": []}
    state.setdefault("history", [])
    state.setdefault("sim_sessions", [])
    return state


def save_state(state):
    tmp = STATE_FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(state, f)
    os.replace(tmp, STATE_FILE)


def update_state(change):
    """Apply change(state) to the state file and return its result."""
    with STATE_LOCK:
        state = load_state()
        result = change(state)
        save_state(state)
        return result


def add_sim_session(start, stop):
    """Remember a session which ran a simulation or replay, its logs are not uploaded automatically."""
    def change(state):
        state["sim_sessions"] = (state["sim_sessions"] + [[start, stop]])[-SIM_SESSIONS_SIZE:]
    update_state(change)


def server_key(server):
    return server.rstrip("/")


def signature(data_stat, log_stat):
    return [[data_stat.st_size, data_stat.st_mtime_ns], [log_stat.st_size, log_stat.st_mtime_ns]]


def scan_pending(server, sessions=(), finished={}, folder=LOGS_DIR, skipped=None):
    """The pairs below folder which were not handled for this server yet, as dicts with
    name, data, log, sig, size, mtime, complete (finished recording) and simulated (recorded during
    a simulation or replay session). skipped: a list to add the pairs to which were skipped (no flight,
    simulation, Don't upload) while unchanged, with "skipped": the result."""
    with STATE_LOCK:
        state = load_state()
    handled = state["servers"].get(server_key(server), {})
    sim_sessions = state["sim_sessions"]
    now = time.time()
    pending = []
    for name, data, log, ds, ls in find_pairs(folder) if os.path.isdir(folder) else ():
        sig = signature(ds, ls)
        if handled.get(name, {}).get("sig") == sig:
            if skipped is not None and handled[name].get("result") in REQUEUE_RESULTS:
                skipped.append({"name": name, "data": data, "log": log, "sig": sig, "size": ds.st_size + ls.st_size,
                                "mtime": max(ds.st_mtime, ls.st_mtime), "complete": True, "simulated": False,
                                "skipped": handled[name]["result"]})
            continue
        pending.append({"name": name, "data": data, "log": log, "sig": sig, "size": ds.st_size + ls.st_size,
                        "mtime": max(ds.st_mtime, ls.st_mtime),
                        "complete": is_complete(data, sig, ds, ls, sessions, finished, now),
                        "simulated": recorded_in(ds, ls, sim_sessions)})
    return pending


def new_entry(name, result, details=""):
    return [time.time(), name, result, details]


def record_result(server, name, sig, result, details=""):
    """Remember what happened to a log (sig None: try again later) and add it to the history."""
    entry = new_entry(name, result, details)

    def change(state):
        if sig is not None:
            state["servers"].setdefault(server_key(server), {})[name] = {"sig": sig, "result": result}
        state["history"] = (state["history"] + [entry])[-HISTORY_SIZE:]
    update_state(change)
    return entry


def ignore_logs(server, logs):
    """Never upload these pending logs (dicts from scan_pending) unless they change."""
    entries = [new_entry(log["name"], "Ignored", "marked Don't upload") for log in logs]

    def change(state):
        handled = state["servers"].setdefault(server_key(server), {})
        for log in logs:
            handled[log["name"]] = {"sig": log["sig"], "result": "Ignored"}
        state["history"] = (state["history"] + entries)[-HISTORY_SIZE:]
    update_state(change)
    return entries


REQUEUE_RESULTS = ("Ignored", "No flight", "Simulation")     # results which "Upload anyway" puts back in the queue


def requeue_logs(server, names):
    """Put logs which were marked Don't upload or skipped without a flight back in the queue,
    returns the history entries; the names done are the entries' names."""
    def change(state):
        handled = state["servers"].setdefault(server_key(server), {})
        names_done = [n for n in names if handled.get(n, {}).get("result") in REQUEUE_RESULTS]
        for n in names_done:
            del handled[n]
        entries = [new_entry(n, "Queued", "Upload anyway") for n in names_done]
        state["history"] = (state["history"] + entries)[-HISTORY_SIZE:]
        return entries
    return update_state(change)


def still_pending(server, name, sig):
    with STATE_LOCK:
        return load_state()["servers"].get(server_key(server), {}).get(name, {}).get("sig") != sig


def upload_new_logs(server, key, sessions=(), finished={}, cancel=None, report=print, record=None,
                    blocked=None, folder=LOGS_DIR, forced={}):
    """Upload the complete pairs below folder which were not handled for this server yet.
    sessions: list of (start, stop) times of finished sessions; finished: {real path of a .data file:
    signature it is complete with, or None for any}; forced: {real path of a .data file: signature}
    to upload even without a flight; cancel: threading.Event to stop early.
    report(str) gets a short status, record(entry) every history entry [time, log, result, details],
    blocked(str) why the server cannot be used now ("" once it can)."""
    pending = scan_pending(server, sessions, finished, folder)
    todo = [p for p in pending if p["complete"]]
    waiting = len(pending) - len(todo)
    waiting_txt = f", {waiting} not finished yet" if waiting else ""

    def add(name, sig, result, details=""):
        entry = record_result(server, name, sig, result, details)
        if record:
            record(entry)

    client = Client(server, key)
    try:
        client.request("GET", "/api/me", timeout=10)
    except (OSError, http.client.HTTPException, RuntimeError) as e:
        refused = isinstance(e, HTTPError) and e.status in (401, 403)
        problem = "API key refused" if refused else "server not reachable"
        if blocked:
            blocked(problem)
        if not todo:
            report(f"Log upload: up to date{waiting_txt}, {problem}")
            return
        report(f"Log upload: {len(todo)} waiting, {problem}")
        with STATE_LOCK:
            history = load_state()["history"]
        result = "Key refused" if refused else "Not reachable"
        if not history or history[-1][2] != result:
            add("", None, result, f"{e} (retried later)")
        return
    if blocked:
        blocked("")
    if not todo:
        report(f"Log upload: up to date{waiting_txt}")
        return
    counts = {"uploaded": 0, "on_server": 0, "skipped": 0, "no_flight": 0, "simulated": 0, "failed": 0}
    for i, p in enumerate(todo):
        name, data, log, sig = p["name"], p["data"], p["log"], p["sig"]
        if cancel is not None and cancel.is_set():
            report(f"Log upload: paused, {len(todo) - i} waiting")
            return
        if not still_pending(server, name, sig):
            continue    # marked Don't upload meanwhile
        if sig[0][0] == 0:
            counts["skipped"] += 1
            add(name, sig, "Skipped", "empty .data file (no telemetry received)")
            continue
        force = forced.get(os.path.realpath(data)) == sig
        if p["simulated"] and not force:
            counts["simulated"] += 1
            add(name, sig, "Simulation", "recorded in a simulation or replay session (Upload anyway to upload it)")
            continue
        report(f"Log upload: verifying {i + 1}/{len(todo)}...")
        try:
            if not force and has_flight(data, log) is False:
                counts["no_flight"] += 1
                add(name, sig, "No flight", "no flight in the log (Upload anyway to upload it)")
                continue
            digest = sha256_file(data)
            known = client.check([digest]).get(digest)
            if known and known.get("has_log") and known.get("mine", True):
                counts["on_server"] += 1
                add(name, sig, "On server", "already uploaded")
                continue
            try:
                reservation = client.reserve(sig[0][0] + sig[1][0], cancel, report)
            except Paused:
                report(f"Log upload: paused, {len(todo) - i} waiting")
                return
            except HTTPError as e:
                report(f"Log upload: stopped, {e}")
                add(name, None, "Failed", f"no upload slot: {e} (retried later)")
                return
            report(f"Log upload: uploading {i + 1}/{len(todo)}...")
            res = client.upload([(name, data), (os.path.splitext(name)[0] + ".log", log)], reservation)
            receipt = (res.get("results") or [{}])[0]
            if receipt.get("status") == "accepted":
                counts["uploaded"] += 1
                add(name, sig, "Uploaded", f"{(sig[0][0] + sig[1][0]) / 1e6:.1f} MB")
            else:
                counts["failed"] += 1
                add(name, sig, "Rejected", receipt.get("reason") or f"upload not accepted: {receipt}")
        except HTTPError as e:
            if e.status in RETRY_STATUS or e.status >= 500:
                report(f"Log upload: stopped, {e}")
                add(name, None, "Failed", f"{e} (retried later)")
                return
            counts["failed"] += 1
            add(name, sig, "Rejected", str(e))
        except (OSError, http.client.HTTPException, RuntimeError) as e:
            report(f"Log upload: stopped, {e}")
            add(name, None, "Failed", f"{e} (retried later)")
            return
    others = ((counts["on_server"], "already on the server"), (counts["skipped"], "skipped (empty)"),
              (counts["no_flight"], "skipped (no flight)"), (counts["simulated"], "skipped (simulation)"),
              (counts["failed"], "rejected"))
    others_txt = "".join(f", {n} {what}" for n, what in others if n)
    report(f"Log upload: {counts['uploaded']} uploaded{others_txt}{waiting_txt}")


def human_size(n):
    """kB, MB or GB, one decimal below 100 (0.3 MB, 10.2 MB, 298 MB, 1.2 GB, 115 GB)."""
    value, unit = (n / 1e9, "GB") if n >= 1e9 else (n / 1e6, "MB") if n >= 1e5 else (n / 1e3, "kB")
    return f"{value:.1f} {unit}" if value < 100 and unit != "kB" else f"{value:.0f} {unit}"


def activity_text(text):
    """A status line as it is shown in the activity bar: the audio file as its microphone and time."""
    m = TRANSCRIBING_RE.match(text)
    name = re.match(r"^(\d\d)_(\d\d)_(\d\d)__(\d\d)_(\d\d)_\d\d__audio__(.+)\.\w+$", m.group(1)) if m else None
    if name:
        speaker = name.group(6).replace("_", " ")
        return f"Transcribing the {speaker} audio of {name.group(4)}:{name.group(5)} · {m.group(2)}%"
    return text


class ChipDelegate(QStyledItemDelegate):
    """Draws the state of a flight's log, video, transcript and audio as a coloured chip (the item's foreground)."""
    def paint(self, painter, option, index):
        text, fg = index.data(), index.data(QtCore.Qt.ForegroundRole)
        if not text or text == "–" or fg is None:
            QStyledItemDelegate.paint(self, painter, option, index)
            return
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        opt.text = ""
        opt.widget.style().drawControl(QStyle.CE_ItemViewItem, opt, painter, opt.widget)
        selected = option.state & QStyle.State_Selected
        color = option.palette.highlightedText().color() if selected else fg.color()
        fm = option.fontMetrics
        w = min(fm.horizontalAdvance(text) + 20, option.rect.width() - 6)
        h = fm.height() + 4
        r = QRectF(option.rect.x() + 3, option.rect.center().y() - h / 2 + 1, w, h)
        painter.save()
        painter.setRenderHint(QPainter.Antialiasing)
        bg = QColor(color)
        bg.setAlpha(70 if selected else 36)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(bg)
        painter.drawRoundedRect(r, h / 2, h / 2)
        painter.setPen(color)
        painter.drawText(r.adjusted(8, 0, -6, 0), QtCore.Qt.AlignVCenter | QtCore.Qt.AlignLeft,
                         fm.elidedText(text, QtCore.Qt.ElideRight, int(w - 14)))
        painter.restore()

    def sizeHint(self, option, index):
        size = QStyledItemDelegate.sizeHint(self, option, index)
        return QtCore.QSize(size.width() + 24, size.height())


class LogUploadWidget(QWidget, Ui_LogUpload):
    """Utilities tab which uploads new logs in a background thread when a server URL and API key
    are set, and shows the pending logs and what happened."""
    status = QtCore.pyqtSignal(str)
    recorded = QtCore.pyqtSignal(list)
    blocked = QtCore.pyqtSignal(str)
    done = QtCore.pyqtSignal()
    videos_done = QtCore.pyqtSignal()
    audio_done = QtCore.pyqtSignal()
    logbook = QtCore.pyqtSignal(object)    # url of a flight, or None
    flights_done = QtCore.pyqtSignal()
    scanned = QtCore.pyqtSignal(str, object)
    pending_scanned = QtCore.pyqtSignal(object)     # (pending, skipped) or None
    cleanup_done = QtCore.pyqtSignal()
    sd_requested = QtCore.pyqtSignal()             # open the SD logs tab
    auto_cleanup_ready = QtCore.pyqtSignal(list)   # what auto clean up deletes

    def __init__(self, parent=None):
        QWidget.__init__(self, parent=parent)
        self.setupUi(self)
        self.timer = QtCore.QTimer(self)
        self.ready_timer = QtCore.QTimer(self)    # run when a waiting log becomes unchanged for QUIET_TIME
        self.ready_timer.setSingleShot(True)
        for table, stretch in ((self.history_table, 3), (self.flights_table, 6), (self.local_table, 5)):
            header = table.horizontalHeader()
            for col in range(stretch):
                header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        self.local_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)     # long SD log paths
        self.local_table.horizontalHeader().setStretchLastSection(False)
        self.local_table.setTextElideMode(QtCore.Qt.ElideMiddle)
        self.thread = None
        self.video_thread = None
        self.audio_thread = None
        self.flights_thread = None
        self.media_queued = []      # start_flight_media calls made while the flights thread ran
        self.cleanup_thread = None
        self.flights = []
        self.media_after_logs = None   # flights whose media wait for their logs
        self.local_items = []          # the logs, videos and audio on this computer (cleanup.collect)
        self.local_shown = []          # the ones in the table, by row
        self.rerun = False
        self.cancel = threading.Event()
        self.video_cancel = threading.Event()     # their own: pausing the log upload does not stop them
        self.audio_cancel = threading.Event()
        self.session = None
        self.session_start = None
        self.session_simulated = False
        self.sessions = []
        self.finished = {}     # real .data path: signature it is complete with (None: any)
        self.forced = {}       # real .data path: signature it is uploaded with even without a flight
        self.pending = []
        self.skipped = []      # logs not uploaded on purpose (no flight, simulation, Don't upload)
        self.pending_scan = False   # True while the logs folder is scanned, "again" to scan once more after it
        self.problem = ""
        self.connection = ""    # result of the last server check: "" (not checked yet), "ok" or the problem
        self.last_status = ""
        self.flights_button.setToolTip(
            "The flights in this computer's logs and what of them is on the log server. Complete uploads their logs, "
            "then what is ticked in the Settings; double-click a flight to open it in the logbook, its transcript "
            "to review it.")
        self.local_button.setToolTip(
            f"The logs, videos and audio on this computer. Not uploaded: why each waits (logs of a session are "
            f"uploaded when it stops, SD logs after the extraction, other logs after {QUIET_TIME // 60} min without "
            f"changes; logs without a flight or of a simulation are skipped). On the log server: what can be deleted "
            f"to free space.")
        self.history_button.setToolTip("What was uploaded, skipped, deleted or failed, newest first")
        self.task_label.setStyleSheet(f"color: {STATE_GREY}")
        self.view_group = QButtonGroup(self)     # one view at a time, History in the activity bar
        for button in (self.flights_button, self.local_button, self.history_button, self.settings_button):
            button.setAutoExclusive(False)
            self.view_group.addButton(button)
            button.toggled.connect(self.show_view)
        self.complete_all_button.clicked.connect(self.complete_all)
        self.sd_button.clicked.connect(self.sd_requested.emit)
        self.review_next_button.clicked.connect(self.review_next)
        self.auto_label.linkActivated.connect(lambda _: self.settings_button.setChecked(True))
        self.transcribing = {}     # audio file name: percent, while transcribed
        self.activity_frame.setStyleSheet(ACTIVITY_STYLE)
        self.notice_frame.setStyleSheet(NOTICE_STYLE)
        self.flights_hint.setStyleSheet(f"color: {STATE_GREY}")
        self.chips = ChipDelegate(self.flights_table)
        for col in (3, 4, 5, 6):
            self.flights_table.setItemDelegateForColumn(col, self.chips)
        self.flights_table.verticalHeader().setDefaultSectionSize(self.fontMetrics().height() + 14)
        self.activity_bar.setFixedWidth(220)
        self.local_table.itemSelectionChanged.connect(self.update_buttons)
        self.local_table.cellDoubleClicked.connect(self.open_local)
        self.local_filter_combo.setSizeAdjustPolicy(QComboBox.AdjustToContents)    # its counts change
        self.local_filter_combo.currentIndexChanged.connect(lambda _: self.fill_local(self.local_items))
        self.upload_selected_button.clicked.connect(lambda: self.upload_local(full=False))
        self.upload_full_button.clicked.connect(lambda: self.upload_local(full=True))
        self.transcribe_button.clicked.connect(self.transcribe_selected)
        self.ignore_button.clicked.connect(self.ignore_selected)
        settings = utils.get_settings()
        days = settings.value("log_upload/cleanup_days", 30, int)
        self.cleanup_days_combo.setCurrentIndex(min(range(len(CLEANUP_DAYS)), key=lambda i: abs(CLEANUP_DAYS[i] - days)))
        self.auto_cleanup_check.setChecked(settings.value("log_upload/auto_cleanup", False, bool))
        self.cleanup_noflight_check.setChecked(settings.value("log_upload/cleanup_no_flight", False, bool))
        for w in (self.cleanup_days_combo, self.auto_cleanup_check, self.cleanup_noflight_check):
            (w.currentIndexChanged if w is self.cleanup_days_combo else w.toggled).connect(self.save_cleanup_settings)
        self.delete_button.clicked.connect(self.delete_selected)
        self.stop_button.clicked.connect(self.stop_task)
        self.status.connect(self.handle_status)
        self.recorded.connect(self.handle_recorded)
        self.blocked.connect(self.handle_blocked)
        self.done.connect(self.handle_done)
        self.upload_button.clicked.connect(self.start)
        self.save_button.clicked.connect(self.save_settings)
        self.server_edit.returnPressed.connect(self.save_settings)
        self.key_edit.returnPressed.connect(self.save_settings)
        self.pause_button.toggled.connect(self.set_paused)
        self.videos_done.connect(self.handle_media_done)
        self.audio_done.connect(self.handle_audio_done)
        self.scanned.connect(self.handle_scanned)
        self.pending_scanned.connect(self.handle_pending_scanned)
        self.cleanup_done.connect(self.handle_cleanup_done)
        self.auto_cleanup_ready.connect(self.handle_auto_cleanup_ready)
        self.scanning = {}     # kind: True while scanning, "again" when asked again meanwhile
        self.whisper_process = None
        self.whisper_ok = False
        self.load_transcription_settings()
        self.whisper_button.clicked.connect(self.install_whisper)
        self.notice_label.linkActivated.connect(lambda _: self.settings_button.setChecked(True))
        review = utils.get_settings().value("log_upload/transcript_review", False, bool)
        self.transcript_mode_combo.setCurrentIndex(1 if review else 0)
        self.transcript_mode_combo.currentIndexChanged.connect(self.save_flights_settings)
        self.flights_table.itemSelectionChanged.connect(self.update_buttons)
        self.flights_table.cellDoubleClicked.connect(
            lambda row, col: self.review_transcript() if col == 5 else self.open_logbook())
        self.review_button.clicked.connect(self.review_transcript)
        self.review_after_transcription = None
        self.logbook_button.clicked.connect(self.open_logbook)
        self.missing_button.clicked.connect(lambda: self.upload_missing())
        self.logbook.connect(self.handle_logbook)
        self.flights_done.connect(self.refresh_flights)
        self.flights_done.connect(self.auto_cleanup)     # after the auto upload of the media
        self.flights_done.connect(self.start_queued_media)
        settings = utils.get_settings()
        self.period_combo.setCurrentIndex(settings.value("log_upload/flights_period", 1, int))
        kinds = settings.value("log_upload/flights_kinds", "", str).split(",")     # none by default
        for kind, check in self.include_checks().items():
            check.setChecked(kind in kinds)
            check.toggled.connect(self.save_flights_settings)
        self.period_combo.currentIndexChanged.connect(self.save_flights_settings)
        self.auto_check.setChecked(settings.value("log_upload/flights_auto", False, bool))
        self.auto_check.toggled.connect(self.toggle_auto)
        self.history_table.itemSelectionChanged.connect(self.update_buttons)
        server, key = self.settings()
        self.server_edit.setText(server)
        self.key_edit.setText(key)
        self.pause_button.setChecked(utils.get_settings().value("log_upload/paused", False, bool))
        self.margin_spin.setValue(utils.get_settings().value("log_upload/video_margin", 30, int))
        self.margin_spin.valueChanged.connect(self.save_margin)
        with STATE_LOCK:
            history = load_state()["history"]
        for entry in history:
            self.add_entry(entry)
        self.timer.timeout.connect(self.start)
        self.timer.start(RETRY_INTERVAL * 1000)
        self.ready_timer.timeout.connect(self.start)
        QtCore.QTimer.singleShot(10000, self.start)
        self.update_whisper()
        if not self.configured():
            self.settings_button.setChecked(True)     # the server first
        self.update_summary()
        self.show_view()
        self.refresh_pending()

    # --- sessions

    def set_session(self, session):
        """Follow the programs of the Operation tab session (SessionWidget)."""
        self.session = session
        session.program_spawned.connect(self.handle_session_started)
        session.programs_all_stopped.connect(self.handle_session_stopped)

    def session_running(self):
        return self.session is not None and self.session.any_program_running()

    def handle_session_started(self):
        # Called for every program of the session: don't rescan the logs (slow on a shared folder),
        # only update the statuses, no log can become complete while recording
        if self.session_start is None:
            self.session_start = time.time() - 1
            self.session_simulated = False
        if any(pw.shortname in SIM_PROGRAMS and pw.state() != QtCore.QProcess.NotRunning
               for pw in self.session.program_widgets):     # not one left stopped from an earlier session
            self.session_simulated = True
        self.cancel.set()
        self.video_cancel.set()
        self.audio_cancel.set()
        self.update_pending_status()

    def handle_session_stopped(self):
        if self.session_start is not None and not self.session_running():
            self.sessions.append((self.session_start, time.time()))
            if self.session_simulated:
                add_sim_session(self.session_start, time.time())
            self.session_start = None
            self.refresh_pending()
            QtCore.QTimer.singleShot(SESSION_STOP_DELAY * 1000, self.start)

    def add_finished_log(self, data_path):
        """A log which is complete, e.g. just extracted from an SD card: upload it now."""
        self.finished[os.path.realpath(data_path)] = None
        self.refresh_pending()
        self.start()

    # --- settings

    def settings(self):
        settings = utils.get_settings()
        return (settings.value("log_upload/server", "", str).strip(),
                settings.value("log_upload/api_key", "", str).strip())

    def configured(self):
        server, key = self.settings()
        return bool(server and key)

    def save_settings(self):
        settings = utils.get_settings()
        settings.setValue("log_upload/server", self.server_edit.text().strip())
        settings.setValue("log_upload/api_key", self.key_edit.text().strip())
        settings.sync()
        self.problem = ""
        self.connection = ""
        self.refresh_pending()
        self.start()
        if self.configured():
            self.flights_button.setChecked(True)

    def set_paused(self, paused):
        settings = utils.get_settings()
        settings.setValue("log_upload/paused", paused)
        settings.sync()
        self.pause_button.setText("Resume" if paused else "Pause")
        if paused:
            self.cancel.set()
            self.status.emit("Log upload: paused")
        else:
            self.start()
        self.refresh_pending()

    # --- uploading

    def start(self):
        server, key = self.settings()
        if not server or not key:
            self.update_summary()
            return
        if self.pause_button.isChecked():
            self.status.emit("Log upload: paused")
            return
        if self.thread is not None and self.thread.is_alive():
            self.rerun = True   # new logs may have finished meanwhile
            return
        if self.session_running():
            self.status.emit("Log upload: waiting for the session to stop")
            return
        try:
            key = resolve_key(key)
        except OSError as e:
            self.connection = f"API key file not readable: {e.strerror}"
            self.status.emit("Log upload: cannot read the API key file")
            return
        if not key:
            self.connection = "API key file empty"
            self.status.emit("Log upload: API key file empty")
            return
        if "API key file" in self.connection:
            self.connection = ""    # readable again
        self.cancel.clear()
        self.rerun = False
        kwargs = {"sessions": list(self.sessions), "finished": dict(self.finished), "forced": dict(self.forced),
                  "cancel": self.cancel,
                  "report": self.status.emit, "record": self.recorded.emit, "blocked": self.blocked.emit}

        def run():
            try:
                upload_new_logs(server, key, **kwargs)
            finally:
                self.done.emit()

        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()
        self.update_pending_status()

    def handle_done(self):
        self.refresh_pending()
        if self.rerun:
            self.start()
        elif self.media_after_logs is not None and not self.session_running():   # else when the session stops
            keys, self.media_after_logs = self.media_after_logs, None
            self.start_flight_media(keys)
        else:
            self.auto_media()
            self.auto_cleanup()
        if self.flights_button.isChecked():
            self.refresh_flights()

    def handle_status(self, text):
        if text.startswith(("Video upload", "Audio", "Transcription", "Scanning", "Flights", "Clean up")):
            self.task_label.setText(text)      # the videos and audio, apart from the log upload
            self.task_label.setToolTip(text)
            busy = TRANSCRIBING_RE.match(text)
            transcribing = {busy.group(1): int(busy.group(2))} if busy else {}
            if transcribing != self.transcribing:
                self.transcribing = transcribing
                self.show_transcribing()
            self.update_buttons()
            return
        self.last_status = text
        self.update_summary()

    def task_running(self):
        return any(t is not None and t.is_alive()
                   for t in (self.video_thread, self.audio_thread, self.flights_thread, self.cleanup_thread))

    def stop_task(self):
        self.video_cancel.set()
        self.audio_cancel.set()
        self.media_after_logs = None
        self.media_queued = []
        self.task_label.setText("Stopping...")

    def handle_blocked(self, problem):
        self.problem = problem
        self.connection = problem or "ok"
        self.update_pending_status()

    def handle_recorded(self, entry):
        self.add_entry(entry)
        name = entry[1]
        if name and entry[2] != "Failed":
            self.pending = [p for p in self.pending if p["name"] != name]
            self.fill_local(self.local_items)

    # --- pending logs

    def refresh_pending(self):
        """Scan the logs folder in a thread (seconds on a slow or shared disk), then show the pending logs."""
        server, _ = self.settings()
        if not server:
            self.handle_pending_scanned(([], []))
            return
        if self.pending_scan:
            self.pending_scan = "again"     # something changed during the scan
            return
        self.pending_scan = True
        sessions, finished = list(self.sessions), dict(self.finished)

        def run():
            try:
                skipped = []
                self.pending_scanned.emit((scan_pending(server, sessions, finished, skipped=skipped), skipped))
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Log upload: cannot scan the logs folder, {e}")
                self.pending_scanned.emit(None)

        threading.Thread(target=run, daemon=True).start()

    def handle_pending_scanned(self, result):
        again = self.pending_scan == "again"
        self.pending_scan = False
        if result is not None:
            self.pending, self.skipped = result
            self.show_pending()
        if again:
            self.refresh_pending()

    def show_pending(self):
        self.fill_local(self.local_items)
        waiting = [p["mtime"] + QUIET_TIME for p in self.pending if not p["complete"]]
        if waiting:
            delay = max(min(waiting) - time.time(), 0) + 5
            self.ready_timer.start(int(min(delay, RETRY_INTERVAL) * 1000))
        else:
            self.ready_timer.stop()
        self.update_summary()

    def next_check(self):
        """Time of the next automatic check, None when it doesn't run (not configured or paused)."""
        if not self.configured() or self.pause_button.isChecked():
            return None
        remaining = [t.remainingTime() for t in (self.timer, self.ready_timer) if t.isActive()]
        return time.time() + min(remaining) / 1000 if remaining else None

    def uploading(self):
        return self.thread is not None and self.thread.is_alive()

    def pending_status(self, p, next_check, failures):
        """State, when it is uploaded and why, for a pending log."""
        if not p["complete"]:
            if self.session_running() and self.session_start is not None and p["mtime"] >= self.session_start:
                return "Recording", "after the session", "Recorded by the running session, uploaded when it stops"
            ready = time.strftime("%H:%M", time.localtime(p["mtime"] + QUIET_TIME))
            return ("Waiting", f"at {ready} (no changes)",
                    f"Still changing: uploaded when unchanged for {QUIET_TIME // 60} min (about {ready}), "
                    f"or select it and press Upload selected")
        if p["sig"][0][0] == 0:
            return "Empty", "skipped", "Empty .data file (no telemetry received), it will be skipped"
        if p["simulated"] and self.forced.get(os.path.realpath(p["data"])) != p["sig"]:
            return ("Simulation", "skipped", "Recorded in a simulation or replay session, it will be skipped; "
                    "select it and press Upload selected to upload it")
        if self.pause_button.isChecked():
            return "Paused", "after Resume", "Uploading is paused"
        if self.session_running():
            return "Ready", "after the session", "Uploaded when the running session stops"
        retry = f"retry at {time.strftime('%H:%M', time.localtime(next_check))}" if next_check else "retried later"
        failed = failures.get(p["name"])
        if failed:
            return "Failed", retry, f"Failed: {failed}"
        if self.problem:
            return "Ready", retry, f"Not uploaded: {self.problem}"
        if self.uploading():
            return "Ready", "uploading now", "Uploaded in the running check"
        return "Ready", "next check", "Uploaded in the next check, or press Check now"

    @property
    def last_failure(self):
        failures = {}
        for row in range(self.history_table.rowCount() - 1, -1, -1):  # oldest first
            name = self.history_table.item(row, 1).text()
            result = self.history_table.item(row, 2).text()
            if name:
                failures.pop(name, None)
                if result == "Failed":
                    failures[name] = self.history_table.item(row, 3).text()
        return failures

    def update_pending_status(self):
        self.fill_local(self.local_items)
        self.update_summary()

    def ignore(self, logs):
        server, _ = self.settings()
        if not server or not logs:
            return
        for entry in ignore_logs(server, logs):
            self.add_entry(entry)
        names = {log["name"] for log in logs}
        self.pending = [p for p in self.pending if p["name"] not in names]
        self.refresh_local()

    def force_logs(self, names):
        """Upload these logs without waiting for QUIET_TIME, as if they were complete, also when they have no
        flight, and the skipped ones anyway."""
        skipped = [p["name"] for p in self.skipped if p["name"] in names]
        if skipped:
            server, _ = self.settings()
            for entry in requeue_logs(server, skipped):
                self.add_entry(entry)
        for p in self.pending + self.skipped:
            if p["name"] in names:
                self.finished[os.path.realpath(p["data"])] = p["sig"]    # until it changes
                self.forced[os.path.realpath(p["data"])] = p["sig"]
        self.refresh_pending()
        self.start()

    def ignore_selected(self):
        names = set(self.selected_local_names("Log"))
        self.ignore([p for p in self.pending if p["name"] in names])

    # --- videos

    def save_margin(self, value):
        settings = utils.get_settings()
        settings.setValue("log_upload/video_margin", value)
        settings.sync()
        if self.flights_button.isChecked():
            self.refresh_flights()     # which media are around a flight

    def scan(self, kind):
        """Scan the flights ("flights") or the files on this computer ("local") in a thread (ffprobe and the .data
        logs take seconds), then fill the table (handle_scanned)."""
        if self.scanning.get(kind):
            self.scanning[kind] = "again"
            return
        self.scanning[kind] = True
        server, _ = self.settings()
        days = (7, 30, 90, None)[self.period_combo.currentIndex()]
        margin = self.margin_spin.value()
        if kind == "flights":
            self.task_label.setText("Flights: reading the logs...")

        def run():
            try:
                if kind == "local":
                    import cleanup
                    self.scanned.emit(kind, (cleanup.collect(server, margin)[0],))
                else:
                    import flight_media as fm
                    self.scanned.emit(kind, (fm.status(server, fm.scan_flights(days), margin),))
            except Exception as e:
                self.status.emit(f"Scanning the {kind}: failed, {e}")
                self.scanned.emit(kind, None)

        threading.Thread(target=run, daemon=True).start()

    def handle_scanned(self, kind, result):
        again = self.scanning.pop(kind, None) == "again"
        if result is not None:
            (self.fill_local if kind == "local" else self.fill_flights)(*result)
        if again:
            self.scan(kind)

    def upload_videos(self, mode, names):
        """Upload the videos with these names, cut per flight (mode "flights") or full, in a background thread."""
        import video_upload as vu
        server, key = self.settings()
        if not server or not key or not names or self.session_running():
            return
        try:
            key = resolve_key(key)
        except OSError as e:
            self.status.emit(f"Video upload: cannot read the API key file ({e.strerror})")
            return
        margin = self.margin_spin.value()

        def run():
            try:
                vu.upload_videos(server, key, names, mode, margin, cancel=self.video_cancel,
                                 report=self.status.emit, add_entry=self.recorded.emit)
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Video upload: failed, {e}")
            finally:
                self.videos_done.emit()

        self.video_cancel.clear()
        self.video_thread = threading.Thread(target=run, daemon=True)
        self.video_thread.start()
        self.update_buttons()

    def handle_media_done(self):
        if self.local_button.isChecked():
            self.refresh_local()
        self.update_buttons()

    # --- audio

    def load_transcription_settings(self):
        settings = utils.get_settings()
        self.engine_combo.setCurrentIndex(1 if settings.value("log_upload/transcribe_engine", "local", str) == "openai" else 0)
        self.model_combo.setCurrentText(settings.value("log_upload/whisper_model", "turbo", str))
        self.language_combo.setCurrentText(settings.value("log_upload/transcribe_language", "auto", str))
        self.openai_key_edit.setText(settings.value("log_upload/openai_key", "", str))
        self.words_edit.setText(settings.value("log_upload/transcribe_words", "", str))
        self.engine_combo.currentIndexChanged.connect(self.save_transcription_settings)
        self.model_combo.currentTextChanged.connect(self.save_transcription_settings)
        self.language_combo.currentTextChanged.connect(self.save_transcription_settings)
        self.openai_key_edit.editingFinished.connect(self.save_transcription_settings)
        self.words_edit.editingFinished.connect(self.save_transcription_settings)
        self.show_engine()

    def save_transcription_settings(self, *_):
        settings = utils.get_settings()
        settings.setValue("log_upload/transcribe_engine", "openai" if self.engine_combo.currentIndex() == 1 else "local")
        settings.setValue("log_upload/whisper_model", self.model_combo.currentText().strip())
        settings.setValue("log_upload/transcribe_language", self.language_combo.currentText().strip())
        settings.setValue("log_upload/openai_key", self.openai_key_edit.text().strip())
        settings.setValue("log_upload/transcribe_words", self.words_edit.text().strip())
        settings.sync()
        self.show_engine()
        self.update_buttons()

    def show_engine(self):
        if hasattr(self, "scanning"):     # (set up after the transcription settings)
            self.update_buttons()

    # --- faster-whisper

    def update_whisper(self):
        """Whether faster-whisper is installed, below the engine; Install when not."""
        import audio_upload as au
        if self.whisper_process is not None:
            return
        version = au.whisper_version()
        if version:
            self.whisper_label.setText(f"✓ faster-whisper {version} installed")
            self.whisper_label.setToolTip("")
            self.whisper_label.setStyleSheet(f"color: {STATE_COLORS['Ready']}")
        else:
            self.whisper_label.setText("Not installed, needed to transcribe here")
            self.whisper_label.setToolTip("faster-whisper transcribes on this computer, offline: about 100 MB, and "
                                          "the model is downloaded at the first transcription")
            self.whisper_label.setStyleSheet(f"color: {WAIT_COLOR}")
        self.whisper_button.setText("Install")
        self.whisper_button.setEnabled(True)
        self.whisper_ok = bool(version)
        self.update_buttons()

    def install_whisper(self):
        """pip install faster-whisper for this Python and the user, in a process (a minute or more)."""
        import audio_upload as au
        command = au.whisper_install_command()
        self.whisper_process = QtCore.QProcess(self)
        self.whisper_process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.whisper_process.finished.connect(self.handle_whisper_installed)
        self.whisper_label.setText("Installing with pip...")
        self.whisper_label.setStyleSheet(f"color: {BUSY_COLOR}")
        self.whisper_button.setEnabled(False)
        self.task_label.setText("Installing faster-whisper...")
        self.whisper_process.start(command[0], command[1:])

    def handle_whisper_installed(self, code, _status):
        import audio_upload as au
        output = bytes(self.whisper_process.readAll()).decode(errors="replace")
        self.whisper_process = None
        au.add_user_site()
        self.task_label.setText("")
        if code == 0 and au.whisper_version():
            self.status.emit(f"Transcription: faster-whisper {au.whisper_version()} installed")
            self.update_whisper()
            return
        self.update_whisper()
        problem = au.whisper_install_problem(output)
        self.whisper_label.setText("Install failed: hover for the fix")
        self.whisper_label.setToolTip(problem)
        self.whisper_label.setStyleSheet(f"color: {STATE_COLORS['Failed']}")
        self.whisper_button.setText("Try again")
        box = QMessageBox(QMessageBox.Warning, "Install faster-whisper", problem,
                          QMessageBox.Ok, self)
        box.setDetailedText(output[-4000:])
        box.exec_()

    def transcription_settings(self):
        language = self.language_combo.currentText().strip()
        return {"engine": "openai" if self.engine_combo.currentIndex() == 1 else "local",
                "model": self.model_combo.currentText().strip() or "turbo",
                "language": "" if language in ("", "auto") else language,
                "openai_key": self.openai_key_edit.text().strip(),
                "words": self.words_edit.text().strip()}

    def handle_audio_done(self):
        self.handle_media_done()
        if self.review_after_transcription:
            self.flights_after_scan = self.review_after_transcription     # open the review once rescanned
            self.review_after_transcription = None
            self.refresh_flights()

    def transcribe_selected(self):
        """Transcribe the selected audio files which are not transcribed yet; when they all are, transcribe them
        again (after asking), with the model of the Settings."""
        import audio_upload as au
        items = [i for i in self.selected_local() if i["kind"] == "Audio"]
        if not items:
            return
        again = all(i.get("lines") is not None for i in items)
        if again and QMessageBox.question(
                self, "Transcribe again",
                f"Transcribe the {len(items)} selected audio file{'s' if len(items) > 1 else ''} again with "
                f"{au.engine_name(self.transcription_settings())}? The transcript is replaced once the new one is "
                "done. A saved flight review keeps its lines: Reset in the review starts from the new "
                "transcription.") != QMessageBox.Yes:
            return
        self.upload_audio(None, {i["name"] for i in items}, again)

    def upload_audio(self, mode, names, again=False):
        """Transcribe the audio files with these names (mode None, again: also when transcribed), or transcribe and
        upload them per flight (mode "flights") or in full, in a background thread."""
        import audio_upload as au
        server, key = self.settings()
        if not names or self.session_running() or mode and (not server or not key):
            return
        if mode:
            try:
                key = resolve_key(key)
            except OSError as e:
                self.status.emit(f"Audio upload: cannot read the API key file ({e.strerror})")
                return
        settings = self.transcription_settings()
        margin = self.margin_spin.value()
        with_audio = self.include_audio_check.isChecked()

        def run():
            try:
                if mode:
                    au.upload_audio(server, key, names, mode, margin, settings, with_audio, cancel=self.audio_cancel,
                                    report=self.status.emit, add_entry=self.recorded.emit)
                else:
                    files = [a for a in au.scan_audio() if a["name"] in names]
                    errors = au.transcribe_files(files, settings, self.audio_cancel, self.status.emit, again)
                    for n, e in errors.items():
                        self.recorded.emit(new_entry(n, "Failed", f"transcription: {e}"))
                    self.status.emit(f"Transcription: {len(files) - len(errors)}/{len(files)} audio files transcribed")
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Audio: failed, {e}")
            finally:
                self.audio_done.emit()

        self.audio_cancel.clear()
        self.audio_thread = threading.Thread(target=run, daemon=True)
        self.audio_thread.start()
        self.update_buttons()

    # --- flights

    def include_checks(self):
        return {"transcript": self.include_transcript_check, "video": self.include_video_check,
                "audio": self.include_audio_check}

    def save_flights_settings(self, *_):
        settings = utils.get_settings()
        settings.setValue("log_upload/flights_period", self.period_combo.currentIndex())
        settings.setValue("log_upload/flights_kinds",
                          ",".join(k for k, c in self.include_checks().items() if c.isChecked()))
        settings.setValue("log_upload/transcript_review", self.review_first())
        settings.sync()
        if self.sender() in (self.period_combo, self.transcript_mode_combo):
            self.refresh_flights()
        self.update_auto_label()

    def review_first(self):
        """True when a transcript is uploaded only after its review."""
        return self.transcript_mode_combo.currentIndex() == 1

    def update_auto_label(self):
        """The header line saying what is uploaded automatically, a link to the Settings."""
        if not self.configured():
            text = "Not set up"
        elif self.pause_button.isChecked():
            text = "Paused"
        else:
            kinds = [k for k, c in self.include_checks().items() if c.isChecked() and self.auto_check.isChecked()]
            names = {"transcript": "transcripts" + (" after review" if self.review_first() else ""),
                     "video": "videos", "audio": "audio"}
            text = "Auto: logs" + "".join(", " + names[k] for k in kinds)
            if self.auto_cleanup_check.isChecked():
                text += ", clean up"
        self.auto_label.setText(f"<a href='settings'>{text}</a>")

    def toggle_auto(self, on):
        settings = utils.get_settings()
        settings.setValue("log_upload/flights_auto", on)
        if on:
            settings.setValue("log_upload/flights_auto_since", time.time())   # not the flights before
        settings.sync()
        self.update_auto_label()
        self.auto_media()

    def auto_media(self):
        """With Auto: upload the ticked media of the flights since Auto was switched on, whose log is on the server
        (after the automatic log upload), in a thread. Not during a session or another video/audio task."""
        if not self.auto_check.isChecked() or not self.configured() or self.session_running() \
                or self.task_running() or self.pause_button.isChecked():
            return
        kinds = {k for k, c in self.include_checks().items() if c.isChecked()}
        if not kinds:
            return
        import flight_media as fm
        server, key = self.settings()
        try:
            key = resolve_key(key)
        except OSError:
            return
        since = utils.get_settings().value("log_upload/flights_auto_since", time.time(), float)
        settings, margin, review = self.transcription_settings(), self.margin_spin.value(), self.review_first()
        self.audio_cancel.clear()

        def run():
            try:
                flights = fm.auto_flights(server, since, margin, kinds)
                if flights:
                    self.status.emit(f"Flights: auto upload for {len(flights)} flight(s)...")
                    fm.upload_flight_media(server, key, flights, margin, kinds, settings, cancel=self.audio_cancel,
                                           report=self.status.emit, add_entry=self.recorded.emit, patience=600,
                                           review=review)
                    self.status.emit("Flights: auto upload done")
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Flights: auto upload failed, {e}")
            finally:
                self.flights_done.emit()

        self.flights_thread = threading.Thread(target=run, daemon=True)
        self.flights_thread.start()
        self.update_buttons()

    def refresh_flights(self):
        self.scan("flights")

    def fill_flights(self, flights):
        if self.task_label.text() == "Flights: reading the logs...":
            self.task_label.setText("")
        self.flights = flights
        selected = set(self.selected_keys())
        ok, grey, todo = QColor(STATE_COLORS["Ready"]), QColor(STATE_GREY), QColor(STATE_COLORS.get("Waiting", "#b07000"))
        self.flights_table.setRowCount(0)
        for f in flights:
            row = self.flights_table.rowCount()
            self.flights_table.insertRow(row)
            minutes, seconds = divmod(int(f["landing"] - f["takeoff"]), 60)
            n = len(f["cameras"])
            cams = f"{n} camera{'s' if n > 1 else ''}"
            if f["audio"] and f["lines"] is None:
                transcript = ("not transcribed", todo, "Transcribed when uploaded or reviewed")
            elif f["audio"] and self.review_first() and not f["transcript_done"] and not f.get("reviewed"):
                transcript = (f"review {f['lines']} lines", todo, "Double-click to review it: it is uploaded once "
                              "reviewed (Settings: transcripts after review)")
            elif f["audio"]:
                transcript = (("✓ " if f["transcript_done"] else "") + f"{f['lines']} lines"
                              + (" (reviewed)" if f.get("reviewed") else ""),
                              ok if f["transcript_done"] else todo, "Double-click to read and review it")
            else:
                transcript = ("–", grey, "No audio recorded during this flight")
            cells = [
                (time.strftime("%d %b %H:%M", time.localtime(f["takeoff"])), None,
                 "\n".join(p["log"] for p in f["logs"])),
                (f["aircraft"], None, ""),
                (f"{minutes}:{seconds:02d}", None, ""),
                self.logs_cell(f, ok, todo),
                ((("✓ " if f["video_done"] else "") + cams) if n else "–", ok if f["video_done"] else todo if n else grey,
                 ", ".join(f["cameras"])),
                transcript,
                (("✓ uploaded" if f["audio_done"] else "not uploaded") if f["audio"] else "–",
                 ok if f["audio_done"] else grey, ", ".join(x["name"] for x in f["audio"])),
            ]
            for col, (value, color, tooltip) in enumerate(cells):
                item = QTableWidgetItem(value)
                item.setToolTip(tooltip or value)
                item.setData(QtCore.Qt.UserRole, f["key"])
                if color is not None:
                    item.setForeground(QBrush(color))
                if col == 2:
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                self.flights_table.setItem(row, col, item)
            if f["key"] in selected:
                self.flights_table.selectRow(row)
        self.flights_button.setText(f"Flights ({len(flights)})" if flights else "Flights")
        self.show_transcribing()
        self.update_notice()
        self.update_buttons()
        key, self.flights_after_scan = getattr(self, "flights_after_scan", None), None
        if key:
            for row in range(self.flights_table.rowCount()):
                if self.flights_table.item(row, 0).data(QtCore.Qt.UserRole) == key:
                    self.flights_table.selectRow(row)
                    self.review_transcript()
                    break

    def show_transcribing(self):
        """The transcript cell of the flights whose audio is being transcribed."""
        if not self.transcribing:
            return
        for row in range(self.flights_table.rowCount()):
            key = self.flights_table.item(row, 0).data(QtCore.Qt.UserRole)
            f = next((f for f in self.flights if f["key"] == key), None)
            percent = next((p for a in (f or {}).get("audio", []) for n, p in self.transcribing.items()
                            if a["name"] == n), None)
            if percent is not None:
                item = self.flights_table.item(row, 5)
                item.setText(f"transcribing {percent}%")
                item.setForeground(QBrush(QColor(BUSY_COLOR)))

    @staticmethod
    def logs_cell(f, ok, todo):
        """(text, color, tooltip) of the logs of a flight: ground and SD, which is on the server, which is missing."""
        import flight_media as fm
        have = {p["source"]: p for p in f["logs"]}
        parts, tips = [], []
        for source, label in fm.SOURCES.items():
            p = have.get(source)
            if p is None:
                parts.append(f"no {label}")
                tips.append(f"{label} log: none" + (" (extract the SD card in the SD logs tab)" if source == "sd" else
                                                    " (recorded by another computer?)"))
            else:
                parts.append(f"✓ {label}" if p["state"] in fm.LOG_OK else f"{label} to upload")
                tips.append(f"{label} log {p['log']}: {p['state'].lower()}")
        done = all(p["state"] in fm.LOG_OK for p in f["logs"])
        return " · ".join(parts), ok if done and len(have) == len(fm.SOURCES) else todo, "\n".join(tips)

    def incomplete_keys(self):
        """The flights which miss their log or a media ticked in the Settings on the server."""
        import flight_media as fm
        kinds = {k for k, c in self.include_checks().items() if c.isChecked()}
        return [f["key"] for f in self.flights if "log_state" in f and
                (f["log_state"] not in ("Uploaded", "On server") or fm.missing(f, kinds))]

    def complete_all(self):
        self.upload_missing(set(self.incomplete_keys()))

    def update_notice(self):
        """The line above the flights when something waits for you: an SD card to extract, transcripts to review."""
        try:
            from log_widget import detect_cards
            cards = detect_cards()
        except Exception:
            cards = []
        review = self.flights_to_review()
        parts = []
        if cards:
            parts.append(f"SD card inserted ({', '.join(os.path.basename(c) for c in cards)}): extract its logs, "
                         f"they are uploaded after.")
        if review:
            parts.append(f"{len(review)} transcript(s) wait for your review before they are uploaded.")
        if self.engine_combo.currentIndex() == 0 and not self.whisper_ok and any(f["audio"] for f in self.flights):
            parts.append("Transcribing needs faster-whisper: <a href='settings'>install it in the Settings</a>.")
        self.notice_label.setText(" ".join(parts))
        self.sd_button.setVisible(bool(cards))
        self.review_next_button.setVisible(bool(review))
        incomplete = len(self.incomplete_keys())
        self.flights_hint.setText(
            (f"{incomplete} of {len(self.flights)} flights miss something on the log server: Complete uploads the "
             f"logs first, then the media ticked in the Settings. " if incomplete else
             "Every flight has what is ticked in the Settings on the log server. " if self.flights else "")
            + "Double-click a transcript to review it, another column to open the flight in the logbook.")

    def flights_to_review(self):
        """The keys of the flights whose transcript waits for its review (Settings: after I review it)."""
        if not self.review_first():
            return []
        return [f["key"] for f in self.flights if f.get("audio") and f.get("lines") is not None
                and not f["transcript_done"] and not f.get("reviewed")]

    def review_next(self):
        keys = self.flights_to_review()
        for row in range(self.flights_table.rowCount()):
            if keys and self.flights_table.item(row, 0).data(QtCore.Qt.UserRole) == keys[0]:
                self.flights_table.selectRow(row)
                self.review_transcript()
                return

    def selected_keys(self):
        return [self.flights_table.item(i.row(), 0).data(QtCore.Qt.UserRole)
                for i in self.flights_table.selectionModel().selectedRows()]

    def upload_missing(self, keys=None):
        """Upload the logs of the selected flights (or these keys) which are not on the server (as with Upload
        selected), then the ticked media of the flights."""
        keys = set(self.selected_keys()) if not keys else keys
        flights = [f for f in self.flights if f["key"] in keys]
        if not flights or self.session_running():
            return
        import flight_media as fm
        logs = [p for f in flights for p in f["logs"] if p["state"] not in fm.LOG_OK]
        for p in logs:
            path = os.path.realpath(p["data"])
            self.finished[path] = p["log_sig"]
            self.forced[path] = p["log_sig"]
        if logs:
            if self.pause_button.isChecked():
                self.task_label.setText("Flights: the log upload is paused, resume it to upload the logs")
                return
            self.media_after_logs = keys
            self.task_label.setText(f"Flights: uploading {len(logs)} log(s) first...")
            self.refresh_pending()
            self.start()
        else:
            self.start_flight_media(keys)
        self.update_buttons()

    def selected_flight(self):
        keys = self.selected_keys()
        return next((f for f in self.flights if len(keys) == 1 and f["key"] == keys[0]), None)

    def review_transcript(self):
        """Open the transcript of the selected flight to review it, transcribed first when needed."""
        flight = self.selected_flight()
        if flight is None or not flight["audio"]:
            return
        if flight["lines"] is None and not flight.get("reviewed"):
            self.transcribe_for_review(flight)
            return
        from transcript_dialog import TranscriptDialog
        dialog = TranscriptDialog(flight, self.margin_spin.value(), self)
        dialog.upload_requested.connect(lambda key: self.start_flight_media({key}, {"transcript"}, force=True))
        dialog.transcribe_requested.connect(self.transcribe_flight_again)
        dialog.finished.connect(lambda *_: self.refresh_flights())
        dialog.show()

    def transcribe_for_review(self, flight, again=False):
        """Transcribe the audio of the flight (again: also when transcribed) in a thread, then open its review."""
        if self.audio_thread is not None and self.audio_thread.is_alive():
            self.status.emit("Transcription: wait until the audio being transcribed is done")
            return
        import audio_upload as au
        settings = self.transcription_settings()
        names = {a["name"] for a in flight["audio"]}
        self.review_after_transcription = flight["key"]

        def run():
            try:
                files = [a for a in au.scan_audio() if a["name"] in names]
                errors = au.transcribe_files(files, settings, self.audio_cancel, self.status.emit, again)
                for n, e in errors.items():
                    self.recorded.emit(new_entry(n, "Failed", f"transcription: {e}"))
                self.status.emit("Transcription: done, opening the review")
            finally:
                self.audio_done.emit()
        self.audio_cancel.clear()
        self.audio_thread = threading.Thread(target=run, daemon=True)
        self.audio_thread.start()
        self.update_buttons()

    def transcribe_flight_again(self, key):
        """Transcribe again from the review (its edits removed), then open the review again."""
        flight = next((f for f in self.flights if f["key"] == key), None)
        if flight is not None and flight["audio"]:
            self.transcribe_for_review(flight, again=True)

    def start_flight_media(self, keys, kinds=None, force=False):
        """Upload the media of these flights: kinds (default: the ticked ones), force: also when uploaded.
        While the flights thread runs (e.g. the auto upload), it is started once that one is done."""
        import flight_media as fm
        if self.flights_thread is not None and self.flights_thread.is_alive():
            self.media_queued.append((set(keys), kinds, force))
            self.status.emit("Flights: waiting for the running upload")
            return
        server, key = self.settings()
        if kinds is None:
            kinds = {k for k, c in self.include_checks().items() if c.isChecked()}
        flights = [f for f in self.flights if f["key"] in keys]
        if force:
            for f in flights:
                for k in kinds:
                    f[f"{k}_done"] = False
        if not kinds or not flights:
            self.refresh_flights()
            return
        try:
            key = resolve_key(key)
        except OSError as e:
            self.status.emit(f"Flights: cannot read the API key file ({e.strerror})")
            return
        settings = self.transcription_settings()
        margin = self.margin_spin.value()
        review = self.review_first() and not force     # Save and upload of a review: force
        self.audio_cancel.clear()

        def run():
            try:
                fm.upload_flight_media(server, key, flights, margin, kinds, settings, cancel=self.audio_cancel,
                                       report=self.status.emit, add_entry=self.recorded.emit, review=review)
                self.status.emit("Flights: done")
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Flights: failed, {e}")
            finally:
                self.flights_done.emit()

        self.flights_thread = threading.Thread(target=run, daemon=True)
        self.flights_thread.start()
        self.update_buttons()

    def start_queued_media(self):
        if self.flights_thread is not None:
            self.flights_thread.join(1)     # flights_done is emitted at its end
        if self.media_queued and not (self.flights_thread is not None and self.flights_thread.is_alive()):
            keys, kinds, force = self.media_queued.pop(0)
            self.start_flight_media(keys, kinds, force)

    def open_logbook(self):
        import flight_media as fm
        server, key = self.settings()
        keys = self.selected_keys()
        flight = next((f for f in self.flights if keys and f["key"] == keys[0]), None)
        if flight is None or not server or not key:
            return
        try:
            key = resolve_key(key)
        except OSError:
            return

        def run():
            try:
                self.logbook.emit(fm.logbook_url(server, key, flight))
            except Exception as e:
                self.status.emit(f"Flights: cannot reach the logbook, {e}")

        threading.Thread(target=run, daemon=True).start()

    def handle_logbook(self, url):
        if url:
            QDesktopServices.openUrl(QtCore.QUrl(url))
        else:
            self.task_label.setText("Flights: the server does not know this flight yet (upload its log first)")

    # --- delete

    def delete_selected(self):
        """Delete the files of the selected flights (in the dialog) or of the selected files."""
        if self.local_button.isChecked():
            self.delete_local()
            return
        keys = set(self.selected_keys())
        self.delete_files(lambda items, flights: __import__("cleanup").for_flights(
            items, [f for f in flights if f["key"] in keys]))

    def save_cleanup_settings(self, *_):
        settings = utils.get_settings()
        settings.setValue("log_upload/cleanup_days", self.cleanup_days())
        settings.setValue("log_upload/auto_cleanup", self.auto_cleanup_check.isChecked())
        settings.setValue("log_upload/cleanup_no_flight", self.cleanup_noflight_check.isChecked())
        settings.sync()
        self.update_auto_label()
        self.update_buttons()
        if self.auto_cleanup_check.isChecked():
            self.auto_cleanup()

    def cleanup_days(self):
        return CLEANUP_DAYS[max(self.cleanup_days_combo.currentIndex(), 0)]

    def delete_local(self):
        """Delete the selected files, permanently, after a confirmation."""
        items = self.selected_local()
        if not items or self.session_running() or self.task_running():
            return
        files = sum(len(i["paths"]) for i in items)
        local = sum(not i["uploaded"] for i in items)
        text = (f"Permanently delete {files} file(s), {human_size(sum(i['size'] for i in items))}, from this "
                f"computer? This cannot be undone.")
        text += (f"\n\n{local} of them are not on the log server: they are lost." if local else
                 " They stay on the log server.")
        box = QMessageBox(QMessageBox.Warning if local else QMessageBox.Question, "Delete", text,
                          QMessageBox.Yes | QMessageBox.Cancel, self)
        box.button(QMessageBox.Yes).setText("Delete")
        box.setDefaultButton(QMessageBox.Cancel)
        if box.exec_() == QMessageBox.Yes:
            self.run_cleanup(items)

    def run_cleanup(self, items, auto=False):
        """Delete the items in a thread (a shared or slow disk)."""
        import cleanup
        server, _ = self.settings()

        def run():
            try:
                entries = cleanup.delete(items, server, report=lambda _: None)
                deleted = [e for e in entries if e[2] == "Deleted"]
                for e in entries:
                    self.recorded.emit(e)
                size = sum(i["size"] for i in items if i["name"] in {e[1] for e in deleted})
                if deleted or not auto:
                    self.status.emit(f"Clean up: {'auto, ' if auto else ''}{len(deleted)} deleted ({human_size(size)})")
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Clean up: failed, {e}")
            finally:
                self.cleanup_done.emit()

        self.cleanup_thread = threading.Thread(target=run, daemon=True)
        self.cleanup_thread.start()
        self.update_buttons()

    def auto_cleanup(self):
        """With Auto: delete what is on the server and older than the days, after the automatic checks (not
        during a session or another task, e.g. the auto upload of the media of a flight)."""
        if not self.auto_cleanup_check.isChecked() or not self.configured() or self.session_running() \
                or self.task_running():
            return
        import cleanup
        server, _ = self.settings()
        days, margin = self.cleanup_days(), self.margin_spin.value()
        no_flight = self.cleanup_noflight_check.isChecked()

        def run():
            try:
                items, _ = cleanup.collect(server, margin)
                todo = cleanup.candidates(items, days, no_flight)
                self.auto_cleanup_ready.emit(todo)
            except Exception as e:
                self.status.emit(f"Clean up: auto failed, {e}")

        threading.Thread(target=run, daemon=True).start()

    def handle_auto_cleanup_ready(self, todo):
        if todo and self.auto_cleanup_check.isChecked() and not self.session_running() and not self.task_running():
            self.run_cleanup(todo, auto=True)

    def handle_cleanup_done(self):
        self.refresh_pending()
        if self.local_button.isChecked():
            self.refresh_local()

    def delete_files(self, select):
        """Clean up (select None) or delete the selected files, in the dialog."""
        if self.session_running() or self.task_running():
            self.task_label.setText("Delete: not while a session or an upload runs")
            return
        from cleanup_dialog import CleanupDialog
        server, _ = self.settings()
        dialog = CleanupDialog(server, self.margin_spin.value(), select, self)
        dialog.deleted.connect(self.handle_deleted)
        dialog.show()

    def handle_deleted(self, entries):
        for entry in entries:
            self.add_entry(entry)
        self.task_label.setText(f"Deleted {sum(e[2] == 'Deleted' for e in entries)} item(s)")
        self.refresh_pending()
        self.show_view()

    # --- on this computer

    def refresh_local(self):
        self.scan("local")

    def local_state(self, item, pending, skipped, next_check, failures):
        """(state, details, color) of a file on this computer: where it is, or why it is not uploaded."""
        if item["uploaded"]:
            details = "" if item["why"] == "on the server" else item["why"]
            return "✓ on the log server", details, STATE_COLORS["Ready"]
        if item["kind"] == "Log" and item["name"] in skipped:
            reason = skipped[item["name"]]["skipped"]
            why = {"No flight": "no flight in the log, the logbook would not show it",
                   "Simulation": "recorded in a simulation or replay session",
                   "Ignored": "marked Don't upload"}.get(reason, reason)
            return f"skipped: {reason.lower()}", why + " (Upload to upload it anyway)", STATE_GREY
        if item["kind"] == "Log" and item["name"] in pending:
            state, when, why = self.pending_status(pending[item["name"]], next_check, failures)
            color = STATE_COLORS.get(state, WAIT_COLOR)
            return f"{state.lower()}, {when}", "" if state == "Ready" else why, color
        details = [] if item["why"] == "not uploaded" else [item["why"]]
        if item["kind"] == "Audio":
            lines = item.get("lines")
            details.append("not transcribed" if lines is None else f"transcribed, {lines} lines")
        details = " · ".join(details)
        return "not uploaded", details, WAIT_COLOR

    def fill_local(self, items):
        self.local_items = items
        uploaded = [i for i in items if i["uploaded"]]
        counts = (len(items) - len(uploaded), f"{len(uploaded)}, {human_size(sum(i['size'] for i in uploaded))}",
                  len(items))
        for n, (text, count) in enumerate(zip(LOCAL_FILTERS, counts)):
            self.local_filter_combo.setItemText(n, f"{text} ({count})")
        mode = self.local_filter_combo.currentIndex()
        shown = [i for i in items if mode == 2 or i["uploaded"] == (mode == 1)]
        shown.sort(key=lambda i: i["mtime"], reverse=mode != 1)     # on the server: the oldest first, to delete
        selected = {(i["kind"], i["name"]) for i in self.selected_local()}
        pending = {p["name"]: p for p in self.pending}
        skipped = {p["name"]: p for p in self.skipped}
        next_check, failures = self.next_check(), self.last_failure
        self.local_shown = shown
        self.local_table.setRowCount(0)
        for row, i in enumerate(shown):
            self.local_table.insertRow(row)
            state, details, color = self.local_state(i, pending, skipped, next_check, failures)
            kind = ("SD log" if "_SD" in os.path.basename(i["name"]) else "Ground log") if i["kind"] == "Log" \
                else i["kind"]
            cells = [QTableWidgetItem(kind), QTableWidgetItem(i["name"]), QTableWidgetItem(human_size(i["size"])),
                     QTableWidgetItem(time.strftime("%Y-%m-%d %H:%M", time.localtime(i["mtime"]))),
                     QTableWidgetItem(state), QTableWidgetItem(details)]
            cells[1].setToolTip("\n".join(i["paths"]))
            cells[2].setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            cells[4].setForeground(QBrush(QColor(color)))
            cells[4].setToolTip(details or state)
            cells[5].setToolTip(details)
            for col, cell in enumerate(cells):
                self.local_table.setItem(row, col, cell)
            if (i["kind"], i["name"]) in selected:
                self.local_table.selectRow(row)
        self.update_buttons()

    def selected_local(self):
        rows = sorted({i.row() for i in self.local_table.selectionModel().selectedRows()})
        return [self.local_shown[r] for r in rows if r < len(self.local_shown)]

    def selected_local_names(self, kind):
        return {i["name"] for i in self.selected_local() if i["kind"] == kind}

    def upload_local(self, full):
        """Upload the selected files: the logs now, the videos and audio per flight or whole (full)."""
        if not full:
            logs = self.selected_local_names("Log")
            if logs:
                self.force_logs(logs)
        mode = "full" if full else "flights"
        if self.selected_local_names("Video"):
            self.upload_videos(mode, self.selected_local_names("Video"))
        if self.selected_local_names("Audio"):
            self.upload_audio(mode, self.selected_local_names("Audio"))

    def open_local(self, row, _col):
        """Double-click: the transcript of an audio file, as text."""
        import audio_upload as au
        i = self.local_shown[row] if row < len(self.local_shown) else None
        if i and i["kind"] == "Audio":
            path = os.path.splitext(os.path.join(au.AUDIO_DIR, i["name"]))[0] + ".txt"
            if os.path.exists(path):
                QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(path))

    # --- view

    def show_view(self, *_):
        sender = self.sender()
        if sender in self.view_group.buttons() and not sender.isChecked():
            return      # the button which was unchecked: the checked one calls again
        pages = ((self.flights_button, self.flights_page), (self.local_button, self.local_page),
                 (self.history_button, self.history_page), (self.settings_button, self.settings_page))
        page = next((p for b, p in pages if b.isChecked()), self.flights_page)
        self.views.setCurrentWidget(page)
        if page is self.flights_page:
            self.refresh_flights()
        elif page is self.local_page:
            self.refresh_local()
        self.update_buttons()

    def update_buttons(self):
        flights_view = self.flights_button.isChecked()
        local_view = self.local_button.isChecked()
        configured = self.configured()
        session = self.session_running()
        busy = session or self.task_running()
        for w in (self.period_combo, self.flights_hint, self.review_button, self.logbook_button, self.missing_button,
                  self.complete_all_button):
            w.setVisible(flights_view)
        for w in (self.local_filter_combo, self.ignore_button, self.transcribe_button, self.upload_full_button,
                  self.upload_selected_button):
            w.setVisible(local_view)
        self.notice_frame.setVisible(flights_view and bool(self.notice_label.text()))
        self.delete_button.setVisible(flights_view or local_view)
        openai = self.engine_combo.currentIndex() == 1
        for w, on in ((self.model_label, not openai), (self.model_combo, not openai), (self.whisper_label, not openai),
                      (self.whisper_button, not openai and not self.whisper_ok),
                      (self.openai_key_label, openai), (self.openai_key_edit, openai)):
            w.setVisible(on)
        self.transcript_mode_combo.setEnabled(self.include_transcript_check.isChecked())
        for w in (self.cleanup_days_combo, self.cleanup_noflight_check):
            w.setEnabled(self.auto_cleanup_check.isChecked())
        self.stop_button.setVisible(self.task_running() or self.media_after_logs is not None)

        # flights
        rows = len(self.flights_table.selectionModel().selectedRows())
        flight = self.selected_flight() if flights_view else None
        flights_busy = self.flights_thread is not None and self.flights_thread.is_alive() or \
            self.media_after_logs is not None
        self.review_button.setEnabled(bool(flight and flight["audio"]))
        self.logbook_button.setEnabled(configured and rows == 1)
        self.missing_button.setEnabled(configured and rows > 0 and not flights_busy and not session)
        incomplete = self.incomplete_keys()
        self.complete_all_button.setText(f"Complete all {len(incomplete)}" if incomplete else "Complete all")
        self.complete_all_button.setEnabled(configured and bool(incomplete) and not flights_busy and not session)

        # on this computer
        items = self.selected_local() if local_view else []
        todo = [i for i in items if not i["uploaded"]]
        media_busy = any(t is not None and t.is_alive() for t in (self.video_thread, self.audio_thread))
        audio_busy = self.audio_thread is not None and self.audio_thread.is_alive()
        self.upload_selected_button.setEnabled(configured and bool(todo) and not session and not media_busy)
        self.upload_full_button.setEnabled(configured and any(i["kind"] != "Log" for i in todo) and not session
                                           and not media_busy)
        audio = [i for i in items if i["kind"] == "Audio"]
        self.transcribe_button.setEnabled(bool(audio) and not session and not audio_busy)
        self.transcribe_button.setText("Transcribe again" if audio and all(i.get("lines") is not None for i in audio)
                                       else "Transcribe")
        pending = {p["name"] for p in self.pending}
        self.ignore_button.setEnabled(configured and any(i["kind"] == "Log" and i["name"] in pending for i in items))

        n = rows if flights_view else len(items)
        self.selection_label.setText(f"{n} selected:" if n else "")
        self.delete_button.setEnabled(n > 0 and not busy)
        self.upload_button.setEnabled(configured and not self.pause_button.isChecked())
        self.pause_button.setEnabled(configured)
        self.update_activity()

    def update_activity(self):
        """The activity bar: the log upload state, and the video, audio or flights task running with its progress."""
        running = self.task_running() or self.media_after_logs is not None
        text = self.task_label.text()
        percent = re.search(r"(\d+)%", text) if running else None
        if percent:
            self.activity_bar.setRange(0, 100)
            self.activity_bar.setValue(int(percent.group(1)))
        elif running:
            self.activity_bar.setRange(0, 0)    # busy, without a measure
        self.activity_bar.setVisible(running)
        self.summary_label.setVisible(not running or not self.configured())   # the log upload, when nothing else runs
        self.task_label.setText(activity_text(text) if running else text)
        self.task_label.setVisible(bool(self.task_label.text()))
        self.task_label.setStyleSheet("" if running else f"color: {STATE_GREY}")
        self.waiting_label.setText("then the media of the flights" if self.media_after_logs is not None else "")

    def update_summary(self):
        server, key = self.settings()
        if not server or not key:
            text = "Enter the log server URL and API key and press Save to upload logs automatically."
            self.connection_label.setText("")
        else:
            last = self.last_status.replace("Log upload: ", "")
            if self.pause_button.isChecked():
                state = "Paused"
            elif self.uploading():
                state = "Checking"
            elif self.session_running():
                state = "Waiting for the session to stop"
            else:
                state = "Idle"
            parts = [f"<b>{state}</b>"]
            for problem in (", server not reachable", ", API key refused"):
                last = last.replace(problem, "")    # shown with the server name
            if last and last != "paused" and not last.startswith("waiting for the session"):
                parts.append(last)
            n = len(self.pending)
            parts.append(f"{n} pending ({human_size(sum(p['size'] for p in self.pending))})" if n
                         else "nothing pending")
            next_check = self.next_check()
            if next_check and not self.uploading():
                parts.append(f"next check {time.strftime('%H:%M', time.localtime(next_check))}")
            text = " · ".join(parts)
            host = urlsplit(server if "//" in server else "//" + server).hostname or server
            if self.connection == "ok":
                self.connection_label.setText(f"<span style='color:{STATE_COLORS['Ready']}'>✔ {host}</span>")
            elif self.connection:
                short = self.connection.split(":")[0]
                self.connection_label.setText(f"<span style='color:{STATE_COLORS['Failed']}'>✖ {host}: {short}</span>")
            else:
                self.connection_label.setText(host)
            self.connection_label.setToolTip(f"Connected to {server}" if self.connection == "ok" else
                                             f"{self.connection} (press Server to change the URL or API key)"
                                             if self.connection else server)
        self.summary_label.setText(text)
        self.update_auto_label()
        self.summary_label.setToolTip(
            f"Server: {server or '-'}\nLogs folder: {LOGS_DIR}\n"
            f"Checks run when a session stops, after an SD log extraction, at start-up, when a waiting log "
            f"becomes ready and every {RETRY_INTERVAL // 60} minutes.")
        self.update_buttons()

    def add_entry(self, entry):
        t, name, result, details = entry
        self.history_table.insertRow(0)
        values = (time.strftime("%Y-%m-%d %H:%M", time.localtime(t)), name, result, details)
        for col, value in enumerate(values):
            item = QTableWidgetItem(value)
            item.setToolTip(value)
            self.history_table.setItem(0, col, item)
        while self.history_table.rowCount() > HISTORY_SIZE:
            self.history_table.removeRow(self.history_table.rowCount() - 1)
