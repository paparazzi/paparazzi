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
logbook detects flights with) are skipped, unless uploaded with "Upload selected" or "Upload anyway".
So are logs recorded during a session of this Paparazzi Center which ran the simulator or the log file player
(a replay logs the old flight again); these sessions are remembered in the state file.
Uploaded, skipped, rejected and ignored ("Don't upload") pairs are remembered in
$PAPARAZZI_HOME/var/log_upload_state.json so they are not hashed or sent again.
The tab lists the pending logs and why they wait, and uploading can be paused.
Its Flights view lists the flights of this computer's logs with their log, videos, transcript and audio
on the server, and uploads what is missing (flight_media.py). Its Videos view uploads the videos recorded by PprzGCS on request, cut per flight or in full (video_upload.py).
Its Audio view transcribes the audio recorded by PprzGCS and uploads the transcripts (and optionally the audio)
per flight or in full (audio_upload.py).
"""
import hashlib
import http.client
import json
import os
import re
import threading
import time
import uuid
from urllib.parse import urlsplit
from PyQt5 import QtCore
from PyQt5.QtGui import QBrush, QColor, QDesktopServices
from PyQt5.QtWidgets import QWidget, QTableWidgetItem, QHeaderView, QMessageBox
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
CAPACITY_WAIT = 60 * 60         # seconds to wait for server capacity before retrying in a later run
RETRY_STATUS = (401, 403, 408, 409, 429)    # HTTP errors on upload which are not about the log itself


class HTTPError(RuntimeError):
    def __init__(self, status, message, retry_after=None):
        RuntimeError.__init__(self, f"HTTP {status}: {message}")
        self.status = status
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

    def request(self, method, path, body=None, headers=None, timeout=None):
        conn_class = http.client.HTTPSConnection if self.https else http.client.HTTPConnection
        c = conn_class(self.host, self.port, timeout=timeout or self.timeout)
        try:
            c.request(method, self.prefix + path, body=body,
                      headers={"Authorization": f"Bearer {self.key}", **(headers or {})})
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
    auto_cleanup_ready = QtCore.pyqtSignal(list)   # what auto clean up deletes     # "videos"/"audio", the scan

    def __init__(self, parent=None):
        QWidget.__init__(self, parent=parent)
        self.setupUi(self)
        self.timer = QtCore.QTimer(self)
        self.ready_timer = QtCore.QTimer(self)    # run when a waiting log becomes unchanged for QUIET_TIME
        self.ready_timer.setSingleShot(True)
        for table, stretch in ((self.history_table, 3), (self.pending_table, 4), (self.videos_table, 4),
                               (self.audio_table, 6), (self.flights_table, 6)):
            header = table.horizontalHeader()
            for col in range(stretch):
                header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        self.thread = None
        self.video_thread = None
        self.videos = []
        self.audio_thread = None
        self.flights_thread = None
        self.flights = []
        self.media_after_logs = None   # flights whose media wait for their logs
        self.audio = []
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
        self.help = {
            "flights": "The flights in this computer's logs and what of them is on the log server. Select flights and "
                       "press \"Upload missing\" to upload their log and what is ticked; double-click a flight to open "
                       "it in the logbook.",
            "pending": f"Logs recorded in a session of this Center are uploaded when the session stops, SD logs after "
                       f"the extraction; other logs after {QUIET_TIME // 60} min without changes. Logs without a flight "
                       f"and logs of simulation or replay sessions are skipped. Select logs and press \"Upload selected\" "
                       f"to upload them earlier, also without a flight. Show skipped lists the logs which were not "
                       f"uploaded (no flight, simulation, Don't upload), to upload them anyway.",
            "history": "What was uploaded, skipped or failed, newest first.",
            "videos": "The videos recorded by PprzGCS. Upload the flights (cut with the margin before and after) or the "
                      "full files, linked to their flights on the server: upload the flight logs first.",
            "cleanup": "Free space on this computer: the logs, videos and audio which are on the log server and were "
                       "not changed for the number of days. Untick what to keep and press Delete ticked; with Auto "
                       "they are deleted after the automatic upload checks.",
            "audio": "The audio recorded by PprzGCS, transcribed per pilot. Upload a transcript per flight (with the "
                     "margin) or per file, optionally with the audio. Double-click a file to read its transcript.",
        }
        self.task_label.setStyleSheet(f"color: {STATE_GREY}")
        for view, button in (("flights", self.flights_button), ("pending", self.pending_button),
                             ("history", self.history_button), ("videos", self.videos_button),
                             ("audio", self.audio_button), ("cleanup", self.cleanup_view_button)):
            button.setToolTip(self.help[view])
        self.settings_button.toggled.connect(self.show_server_box)
        self.cleanup_view_button.toggled.connect(self.show_view)
        self.cleanup_table.itemChanged.connect(lambda *_: self.update_buttons())
        self.cleanup_delete_button.clicked.connect(self.delete_ticked)
        self.cleanup_thread = None
        self.cleanup_items = []
        settings = utils.get_settings()
        days = settings.value("log_upload/cleanup_days", 30, int)
        self.cleanup_days_combo.setCurrentIndex(min(range(len(CLEANUP_DAYS)), key=lambda i: abs(CLEANUP_DAYS[i] - days)))
        self.auto_cleanup_check.setChecked(settings.value("log_upload/auto_cleanup", False, bool))
        self.cleanup_noflight_check.setChecked(settings.value("log_upload/cleanup_no_flight", False, bool))
        self.cleanup_noflight_check.toggled.connect(self.save_cleanup_settings)
        header = self.cleanup_table.horizontalHeader()
        for col in (0, 1, 3, 4, 5):
            header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.Stretch)
        header.setStretchLastSection(False)
        self.cleanup_days_combo.currentIndexChanged.connect(self.save_cleanup_settings)
        self.auto_cleanup_check.toggled.connect(self.save_cleanup_settings)
        self.show_server_box()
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
        self.pending_button.toggled.connect(self.show_view)
        self.history_button.toggled.connect(self.show_view)
        self.videos_button.toggled.connect(self.show_view)
        self.videos_table.itemSelectionChanged.connect(self.update_buttons)
        self.video_flights_button.clicked.connect(lambda: self.upload_videos("flights"))
        self.video_full_button.clicked.connect(lambda: self.upload_videos("full"))
        self.videos_done.connect(self.handle_videos_done)
        self.audio_button.toggled.connect(self.show_view)
        self.audio_table.itemSelectionChanged.connect(self.update_buttons)
        self.audio_table.cellDoubleClicked.connect(self.open_transcript)
        self.transcribe_button.clicked.connect(lambda: self.upload_audio(None))
        self.audio_flights_button.clicked.connect(lambda: self.upload_audio("flights"))
        self.audio_full_button.clicked.connect(lambda: self.upload_audio("full"))
        self.audio_done.connect(self.handle_audio_done)
        self.scanned.connect(self.handle_scanned)
        self.pending_scanned.connect(self.handle_pending_scanned)
        self.cleanup_done.connect(self.handle_cleanup_done)
        self.auto_cleanup_ready.connect(self.handle_auto_cleanup_ready)
        self.scanning = {}     # kind: True while scanning, "again" when asked again meanwhile
        self.load_transcription_settings()
        self.flights_button.toggled.connect(self.show_view)
        self.flights_table.itemSelectionChanged.connect(self.update_buttons)
        self.flights_table.cellDoubleClicked.connect(
            lambda row, col: self.review_transcript() if col == 5 else self.open_logbook())
        self.review_button.clicked.connect(self.review_transcript)
        self.review_after_transcription = None
        self.logbook_button.clicked.connect(self.open_logbook)
        self.missing_button.clicked.connect(self.upload_missing)
        self.logbook.connect(self.handle_logbook)
        self.flights_done.connect(self.refresh_flights)
        self.flights_done.connect(self.auto_cleanup)     # after the auto upload of the media
        settings = utils.get_settings()
        self.period_combo.setCurrentIndex(settings.value("log_upload/flights_period", 1, int))
        kinds = settings.value("log_upload/flights_kinds", "", str).split(",")     # none by default
        for kind, check in self.include_checks().items():
            check.setChecked(kind in kinds)
            check.toggled.connect(self.save_flights_settings)
        self.period_combo.currentIndexChanged.connect(self.save_flights_settings)
        self.auto_check.setChecked(settings.value("log_upload/flights_auto", False, bool))
        self.auto_check.toggled.connect(self.toggle_auto)
        self.force_button.clicked.connect(self.force_selected)
        self.ignore_button.clicked.connect(self.ignore_selected)
        self.ignore_all_button.clicked.connect(self.ignore_all)
        self.pending_table.itemSelectionChanged.connect(self.update_buttons)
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
        self.show_skipped_check.setChecked(utils.get_settings().value("log_upload/show_skipped", False, bool))
        self.show_skipped_check.toggled.connect(self.toggle_skipped)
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
        self.fill_pending()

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

    def show_server_box(self, *_):
        """The URL and API key only when asked (Server) or not configured: a problem shows on the status line."""
        self.server_box.setVisible(self.settings_button.isChecked() or not self.configured())

    def save_settings(self):
        self.settings_button.setChecked(False)
        settings = utils.get_settings()
        settings.setValue("log_upload/server", self.server_edit.text().strip())
        settings.setValue("log_upload/api_key", self.key_edit.text().strip())
        settings.sync()
        self.problem = ""
        self.connection = ""
        self.refresh_pending()
        self.start()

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
            self.fill_pending()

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
        self.fill_pending()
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

    def fill_pending(self):
        selected = {self.pending_table.item(i.row(), 0).text() for i in self.pending_table.selectionModel().selectedRows()}
        self.pending_table.setRowCount(0)
        shown = self.pending + (self.skipped if self.show_skipped_check.isChecked() else [])
        for p in sorted(shown, key=lambda p: p["name"], reverse=True):
            row = self.pending_table.rowCount()
            self.pending_table.insertRow(row)
            values = (p["name"], human_size(p["size"]),
                      time.strftime("%Y-%m-%d %H:%M", time.localtime(p["mtime"])), "", "")
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(value)
                if col == 1:
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                self.pending_table.setItem(row, col, item)
            if p["name"] in selected:
                self.pending_table.selectRow(row)
        self.update_pending_status()

    def toggle_skipped(self, on):
        settings = utils.get_settings()
        settings.setValue("log_upload/show_skipped", on)
        settings.sync()
        self.fill_pending()

    def update_pending_status(self):
        by_name = {p["name"]: p for p in self.skipped + self.pending}
        next_check, failures = self.next_check(), self.last_failure
        reasons = {"No flight": "No flight found in the log (the logbook would not show it)",
                   "Simulation": "Recorded in a simulation or replay session",
                   "Ignored": "Marked Don't upload"}
        for row in range(self.pending_table.rowCount()):
            p = by_name[self.pending_table.item(row, 0).text()]
            if p.get("skipped"):
                state, when = p["skipped"], "not uploaded"
                why = f"{reasons.get(state, state)}: select it and press Upload selected to upload it anyway"
                for col in range(3):
                    self.pending_table.item(row, col).setForeground(QBrush(QColor(STATE_GREY)))
            else:
                state, when, why = self.pending_status(p, next_check, failures)
            for col, text in ((3, state), (4, when)):
                item = QTableWidgetItem(text)
                item.setToolTip(why)
                if col == 3:
                    item.setForeground(QBrush(QColor(STATE_COLORS.get(state, STATE_GREY))))
                self.pending_table.setItem(row, col, item)
        n = len(self.pending)
        self.pending_button.setText(f"Pending ({n})" if n else "Pending")
        self.show_skipped_check.setText(f"Show skipped ({len(self.skipped)})")
        self.update_summary()
        self.update_buttons()

    def selected_names(self, table):
        return [table.item(i.row(), 1 if table is self.history_table else 0).text()
                for i in table.selectionModel().selectedRows()]

    def ignore(self, logs):
        server, _ = self.settings()
        if not server or not logs:
            return
        for entry in ignore_logs(server, logs):
            self.add_entry(entry)
        names = {log["name"] for log in logs}
        self.pending = [p for p in self.pending if p["name"] not in names]
        self.fill_pending()

    def force_selected(self):
        """Upload the selected pending logs without waiting for QUIET_TIME, as if they were complete,
        also when they have no flight, and the selected skipped logs anyway."""
        names = set(self.selected_names(self.pending_table))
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
        names = set(self.selected_names(self.pending_table))
        self.ignore([p for p in self.pending if p["name"] in names])

    def ignore_all(self):
        self.ignore(list(self.pending))

    # --- videos

    def save_margin(self, value):
        settings = utils.get_settings()
        settings.setValue("log_upload/video_margin", value)
        settings.sync()
        if self.flights_button.isChecked():
            self.refresh_flights()     # which media are around a flight

    def scan(self, kind):
        """Scan the videos or audio files and the flights of their time in a thread (ffprobe and the .data logs
        take seconds), then fill the table (handle_scanned)."""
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
            import audio_upload as au
            import video_upload as vu
            try:
                if kind == "cleanup":
                    import cleanup
                    self.scanned.emit(kind, (cleanup.collect(server, margin)[0],))
                    return
                if kind == "flights":
                    import flight_media as fm
                    flights = fm.scan_flights(days)
                    self.scanned.emit(kind, (fm.status(server, flights, margin),))
                    return
                m = vu if kind == "videos" else au
                done = m.handled(server) if server else {}
                items = vu.scan_videos() if kind == "videos" else au.scan_audio()
                flights = {}
                if items:
                    found = vu.find_flights(min(x["start"] for x in items), max(x["end"] for x in items))
                    for x in items:
                        flights[x["name"]] = sum(1 for a, b in found if b >= x["start"] and a <= x["end"])
                self.scanned.emit(kind, (items, flights, done))
            except Exception as e:
                self.status.emit(f"Scanning the {kind}: failed, {e}")
                self.scanned.emit(kind, None)

        threading.Thread(target=run, daemon=True).start()

    def handle_scanned(self, kind, result):
        again = self.scanning.pop(kind, None) == "again"
        if result is not None:
            {"videos": self.fill_videos, "audio": self.fill_audio, "flights": self.fill_flights,
             "cleanup": self.fill_cleanup}[kind](*result)
        if again:
            self.scan(kind)

    def refresh_videos(self):
        self.scan("videos")

    def fill_videos(self, videos, flights, done):
        self.videos = videos
        selected = set(self.selected_names(self.videos_table))
        self.videos_table.setRowCount(0)
        for v in sorted(self.videos, key=lambda v: v["name"], reverse=True):
            row = self.videos_table.rowCount()
            self.videos_table.insertRow(row)
            minutes, seconds = divmod(int(v["end"] - v["start"]), 60)
            entry = done.get(v["name"])
            if v["recording"]:
                state, why = "Recording", "Still being written by PprzGCS"
            elif entry and entry["sig"] == v["sig"]:
                state, why = entry["result"], "See the History for the uploaded clips"
            else:
                state, why = "Not uploaded", "Select it and press Upload flights or Upload full"
            values = (v["name"], human_size(v["size"]), f"{minutes}:{seconds:02d}", str(flights.get(v["name"], 0)), state)
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(why if col == 4 else value)
                if col in (1, 2, 3):
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                if col == 4:
                    color = STATE_COLORS["Ready"] if state == "Uploaded" else STATE_GREY
                    item.setForeground(QBrush(QColor(color)))
                self.videos_table.setItem(row, col, item)
            if v["name"] in selected:
                self.videos_table.selectRow(row)
        n = len(self.videos)
        self.videos_button.setText(f"Videos ({n})" if n else "Videos")
        self.update_buttons()

    def upload_videos(self, mode):
        """Upload the selected videos, cut per flight (mode "flights") or full, in a background thread."""
        import video_upload as vu
        server, key = self.settings()
        names = set(self.selected_names(self.videos_table))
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

    def handle_videos_done(self):
        self.refresh_videos()

    # --- audio

    def load_transcription_settings(self):
        settings = utils.get_settings()
        self.engine_combo.setCurrentIndex(1 if settings.value("log_upload/transcribe_engine", "local", str) == "openai" else 0)
        self.model_combo.setCurrentText(settings.value("log_upload/whisper_model", "small", str))
        self.language_combo.setCurrentText(settings.value("log_upload/transcribe_language", "auto", str))
        self.openai_key_edit.setText(settings.value("log_upload/openai_key", "", str))
        self.words_edit.setText(settings.value("log_upload/transcribe_words", "", str))
        self.with_audio_check.setChecked(settings.value("log_upload/upload_audio", False, bool))
        self.engine_combo.currentIndexChanged.connect(self.save_transcription_settings)
        self.model_combo.currentTextChanged.connect(self.save_transcription_settings)
        self.language_combo.currentTextChanged.connect(self.save_transcription_settings)
        self.openai_key_edit.editingFinished.connect(self.save_transcription_settings)
        self.words_edit.editingFinished.connect(self.save_transcription_settings)
        self.with_audio_check.toggled.connect(self.save_transcription_settings)
        self.show_engine()

    def save_transcription_settings(self, *_):
        settings = utils.get_settings()
        settings.setValue("log_upload/transcribe_engine", "openai" if self.engine_combo.currentIndex() == 1 else "local")
        settings.setValue("log_upload/whisper_model", self.model_combo.currentText().strip())
        settings.setValue("log_upload/transcribe_language", self.language_combo.currentText().strip())
        settings.setValue("log_upload/openai_key", self.openai_key_edit.text().strip())
        settings.setValue("log_upload/transcribe_words", self.words_edit.text().strip())
        settings.setValue("log_upload/upload_audio", self.with_audio_check.isChecked())
        settings.sync()
        self.show_engine()
        self.update_buttons()

    def show_engine(self):
        if hasattr(self, "help"):     # (set up after the transcription settings)
            self.update_buttons()

    def transcription_settings(self):
        language = self.language_combo.currentText().strip()
        return {"engine": "openai" if self.engine_combo.currentIndex() == 1 else "local",
                "model": self.model_combo.currentText().strip() or "small",
                "language": "" if language in ("", "auto") else language,
                "openai_key": self.openai_key_edit.text().strip(),
                "words": self.words_edit.text().strip()}

    def refresh_audio(self):
        self.scan("audio")

    def fill_audio(self, audio, flights, done):
        self.audio = audio
        selected = set(self.selected_names(self.audio_table))
        self.audio_table.setRowCount(0)
        for a in sorted(self.audio, key=lambda a: a["name"], reverse=True):
            row = self.audio_table.rowCount()
            self.audio_table.insertRow(row)
            minutes, seconds = divmod(int(a["end"] - a["start"]), 60)
            t = a["transcript"]
            if a["recording"]:
                transcript, ttip = "-", "Still being recorded"
            elif t:
                transcript = f"{len(t['segments'])} lines" if t["segments"] else "no speech"
                ttip = f"Transcribed with {t['engine']}, double-click to open it"
            else:
                transcript, ttip = "Not yet", "Press Transcribe, or it is transcribed when uploaded"
            entry = done.get(a["name"])
            if a["recording"]:
                state, why = "Recording", "Still being written by PprzGCS"
            elif entry and entry["sig"] == a["sig"]:
                state, why = entry["result"], "See the History for the uploaded transcripts"
            else:
                state, why = "Not uploaded", "Select it and press Upload flights or Upload full"
            values = (a["name"], human_size(a["size"]), f"{minutes}:{seconds:02d}", ", ".join(a["speakers"]),
                      str(flights.get(a["name"], 0)), transcript, state)
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(why if col == 6 else ttip if col == 5 else value)
                if col in (1, 2, 4):
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                if col in (5, 6):
                    good = state == "Uploaded" if col == 6 else t is not None
                    item.setForeground(QBrush(QColor(STATE_COLORS["Ready"] if good else STATE_GREY)))
                self.audio_table.setItem(row, col, item)
            if a["name"] in selected:
                self.audio_table.selectRow(row)
        n = len(self.audio)
        self.audio_button.setText(f"Audio ({n})" if n else "Audio")
        self.update_buttons()

    def handle_audio_done(self):
        self.refresh_audio()
        if self.review_after_transcription:
            self.flights_after_scan = self.review_after_transcription     # open the review once rescanned
            self.review_after_transcription = None
            self.refresh_flights()

    def open_transcript(self, row, _col):
        import audio_upload as au
        name = self.audio_table.item(row, 0).text()
        path = os.path.splitext(os.path.join(au.AUDIO_DIR, name))[0] + ".txt"
        if os.path.exists(path):
            QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(path))

    def upload_audio(self, mode):
        """Transcribe the selected audio files (mode None), or transcribe and upload them per flight (mode "flights")
        or in full, in a background thread."""
        import audio_upload as au
        server, key = self.settings()
        names = set(self.selected_names(self.audio_table))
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
        with_audio = self.with_audio_check.isChecked()

        def run():
            try:
                if mode:
                    au.upload_audio(server, key, names, mode, margin, settings, with_audio, cancel=self.audio_cancel,
                                    report=self.status.emit, add_entry=self.recorded.emit)
                else:
                    files = [a for a in au.scan_audio() if a["name"] in names]
                    errors = au.transcribe_files(files, settings, self.audio_cancel, self.status.emit)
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
        settings.sync()
        if self.sender() is self.period_combo:
            self.refresh_flights()

    def toggle_auto(self, on):
        settings = utils.get_settings()
        settings.setValue("log_upload/flights_auto", on)
        if on:
            settings.setValue("log_upload/flights_auto_since", time.time())   # not the flights before
        settings.sync()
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
        settings, margin = self.transcription_settings(), self.margin_spin.value()
        self.audio_cancel.clear()

        def run():
            try:
                flights = fm.auto_flights(server, since, margin, kinds)
                if flights:
                    self.status.emit(f"Flights: auto upload for {len(flights)} flight(s)...")
                    fm.upload_flight_media(server, key, flights, margin, kinds, settings, cancel=self.audio_cancel,
                                           report=self.status.emit, add_entry=self.recorded.emit, patience=600)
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
            log_ok = f["log_state"] in ("Uploaded", "On server")
            n = len(f["cameras"])
            cams = f"{n} camera{'s' if n > 1 else ''}"
            if f["audio"] and f["lines"] is None:
                transcript = ("not transcribed", todo, "Transcribed when uploaded, or press Transcribe in the Audio view")
            elif f["audio"]:
                transcript = (("✓ " if f["transcript_done"] else "") + f"{f['lines']} lines"
                              + (" (reviewed)" if f.get("reviewed") else ""),
                              ok if f["transcript_done"] else todo, "Double-click to read and review it")
            else:
                transcript = ("–", grey, "No audio recorded during this flight")
            cells = [
                (time.strftime("%d %b %H:%M", time.localtime(f["takeoff"])), None, f["log"]),
                (f["aircraft"], None, ""),
                (f"{minutes}:{seconds:02d}", None, ""),
                ("✓ on server" if log_ok else f["log_state"].lower(), ok if log_ok else todo, f["log"]),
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
        self.update_buttons()
        key, self.flights_after_scan = getattr(self, "flights_after_scan", None), None
        if key:
            for row in range(self.flights_table.rowCount()):
                if self.flights_table.item(row, 0).data(QtCore.Qt.UserRole) == key:
                    self.flights_table.selectRow(row)
                    self.review_transcript()
                    break

    def selected_keys(self):
        return [self.flights_table.item(i.row(), 0).data(QtCore.Qt.UserRole)
                for i in self.flights_table.selectionModel().selectedRows()]

    def upload_missing(self):
        """Upload the logs of the selected flights which are not on the server (as with Upload selected), then
        the ticked media of the flights."""
        keys = set(self.selected_keys())
        flights = [f for f in self.flights if f["key"] in keys]
        if not flights or self.session_running():
            return
        logs = [f for f in flights if f["log_state"] not in ("Uploaded", "On server")]
        for f in logs:
            path = os.path.realpath(f["data"])
            self.finished[path] = f["log_sig"]
            self.forced[path] = f["log_sig"]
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
            if self.audio_thread is not None and self.audio_thread.is_alive():
                return
            import audio_upload as au
            settings = self.transcription_settings()
            names = {a["name"] for a in flight["audio"]}
            self.review_after_transcription = flight["key"]

            def run():
                try:
                    files = [a for a in au.scan_audio() if a["name"] in names]
                    au.transcribe_files(files, settings, self.audio_cancel, self.status.emit)
                    self.status.emit("Transcription: done, opening the review")
                finally:
                    self.audio_done.emit()
            self.audio_cancel.clear()
            self.audio_thread = threading.Thread(target=run, daemon=True)
            self.audio_thread.start()
            self.update_buttons()
            return
        from transcript_dialog import TranscriptDialog
        dialog = TranscriptDialog(flight, self.margin_spin.value(), self)
        dialog.upload_requested.connect(lambda key: self.start_flight_media({key}, {"transcript"}, force=True))
        dialog.finished.connect(lambda *_: self.refresh_flights())
        dialog.show()

    def start_flight_media(self, keys, kinds=None, force=False):
        """Upload the media of these flights: kinds (default: the ticked ones), force: also when uploaded."""
        import flight_media as fm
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
        self.audio_cancel.clear()

        def run():
            try:
                fm.upload_flight_media(server, key, flights, margin, kinds, settings, cancel=self.audio_cancel,
                                       report=self.status.emit, add_entry=self.recorded.emit)
                self.status.emit("Flights: done")
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Flights: failed, {e}")
            finally:
                self.flights_done.emit()

        self.flights_thread = threading.Thread(target=run, daemon=True)
        self.flights_thread.start()
        self.update_buttons()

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
        """Delete the files of the selection in the current view."""
        if self.flights_button.isChecked():
            keys = set(self.selected_keys())
            self.delete_files(lambda items, flights: __import__("cleanup").for_flights(
                items, [f for f in flights if f["key"] in keys]))
            return
        kind, table = ("Log", self.pending_table) if self.pending_button.isChecked() else \
            ("Video", self.videos_table) if self.videos_button.isChecked() else ("Audio", self.audio_table)
        names = set(self.selected_names(table))
        self.delete_files(lambda items, flights: [i for i in items if i["kind"] == kind and i["name"] in names])

    def save_cleanup_settings(self, *_):
        settings = utils.get_settings()
        settings.setValue("log_upload/cleanup_days", self.cleanup_days())
        settings.setValue("log_upload/auto_cleanup", self.auto_cleanup_check.isChecked())
        settings.setValue("log_upload/cleanup_no_flight", self.cleanup_noflight_check.isChecked())
        settings.sync()
        if self.sender() in (self.cleanup_days_combo, self.cleanup_noflight_check):
            self.fill_cleanup(self.cleanup_items)
        elif self.auto_cleanup_check.isChecked():
            self.auto_cleanup()

    def cleanup_days(self):
        return CLEANUP_DAYS[max(self.cleanup_days_combo.currentIndex(), 0)]

    def refresh_cleanup(self):
        self.scan("cleanup")

    def cleanup_candidates(self, items):
        import cleanup
        return cleanup.candidates(items, self.cleanup_days(), self.cleanup_noflight_check.isChecked())

    def fill_cleanup(self, items):
        self.cleanup_items = items
        shown = self.cleanup_candidates(items)
        unticked = {self.cleanup_table.item(r, 2).text() for r in range(self.cleanup_table.rowCount())
                    if self.cleanup_table.item(r, 0).checkState() != QtCore.Qt.Checked}
        self.cleanup_shown = shown
        self.cleanup_table.blockSignals(True)
        self.cleanup_table.setRowCount(0)
        for row, i in enumerate(shown):
            self.cleanup_table.insertRow(row)
            check = QTableWidgetItem()
            check.setFlags(QtCore.Qt.ItemIsUserCheckable | QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
            check.setCheckState(QtCore.Qt.Unchecked if i["name"] in unticked else QtCore.Qt.Checked)
            cells = [check, QTableWidgetItem(i["kind"]), QTableWidgetItem(i["name"]),
                     QTableWidgetItem(human_size(i["size"])),
                     QTableWidgetItem(time.strftime("%Y-%m-%d", time.localtime(i["mtime"]))),
                     QTableWidgetItem(("✓ " if i["uploaded"] else "✖ not on the server: ") + i["why"])]
            cells[2].setToolTip("\n".join(i["paths"]))
            cells[3].setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            cells[5].setForeground(QBrush(QColor(STATE_COLORS["Ready"] if i["uploaded"] else "#e65100")))
            for col, cell in enumerate(cells):
                self.cleanup_table.setItem(row, col, cell)
        self.cleanup_table.blockSignals(False)
        total = sum(i["size"] for i in shown)
        self.cleanup_view_button.setText(f"Clean up ({human_size(total)})" if shown else "Clean up")
        self.update_buttons()

    def cleanup_ticked(self):
        shown = getattr(self, "cleanup_shown", [])
        return [i for row, i in enumerate(shown) if row < self.cleanup_table.rowCount()
                and self.cleanup_table.item(row, 0).checkState() == QtCore.Qt.Checked]

    def delete_ticked(self):
        ticked = self.cleanup_ticked()
        if not ticked or self.session_running() or self.task_running():
            return
        files = sum(len(i["paths"]) for i in ticked)
        local = sum(not i["uploaded"] for i in ticked)
        text = (f"Permanently delete {files} file(s), {human_size(sum(i['size'] for i in ticked))}, from this "
                f"computer? This cannot be undone.")
        text += (f"\n\n{local} file(s) without a flight are not on the log server: they are lost." if local else
                 " They stay on the log server.")
        box = QMessageBox(QMessageBox.Warning if local else QMessageBox.Question, "Clean up", text,
                          QMessageBox.Yes | QMessageBox.Cancel, self)
        box.button(QMessageBox.Yes).setText("Delete")
        box.setDefaultButton(QMessageBox.Cancel)
        if box.exec_() == QMessageBox.Yes:
            self.run_cleanup(ticked)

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
        if self.cleanup_view_button.isChecked():
            self.refresh_cleanup()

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

    # --- view

    def show_view(self, *_):
        view = "flights" if self.flights_button.isChecked() else "videos" if self.videos_button.isChecked() else \
            "audio" if self.audio_button.isChecked() else "pending" if self.pending_button.isChecked() else \
            "cleanup" if self.cleanup_view_button.isChecked() else "history"
        if view == "flights":
            self.views.setCurrentWidget(self.flights_page)
            self.refresh_flights()
        elif view == "cleanup":
            self.views.setCurrentWidget(self.cleanup_page)
            self.refresh_cleanup()
        elif self.videos_button.isChecked():
            self.views.setCurrentWidget(self.videos_page)
            self.refresh_videos()
        elif self.audio_button.isChecked():
            self.views.setCurrentWidget(self.audio_page)
            self.refresh_audio()
        else:
            self.views.setCurrentWidget(self.pending_page if self.pending_button.isChecked() else self.history_page)
        self.update_buttons()

    def update_buttons(self):
        pending_view = self.pending_button.isChecked()
        videos_view = self.videos_button.isChecked()
        configured = self.configured()
        self.force_button.setVisible(pending_view)
        self.ignore_button.setVisible(pending_view)
        self.ignore_all_button.setVisible(pending_view)
        self.show_skipped_check.setVisible(pending_view)
        audio_view = self.audio_button.isChecked()
        flights_view = self.flights_button.isChecked()
        for w in (self.period_combo, self.include_label, self.include_transcript_check, self.include_video_check,
                  self.include_audio_check, self.auto_check):
            w.setVisible(flights_view)
        for w in (self.engine_label, self.engine_combo, self.language_label, self.language_combo, self.words_label,
                  self.words_edit):
            w.setVisible(audio_view)
        openai = self.engine_combo.currentIndex() == 1
        self.model_label.setVisible(audio_view and not openai)
        self.model_combo.setVisible(audio_view and not openai)
        self.openai_key_label.setVisible(audio_view and openai)
        self.openai_key_edit.setVisible(audio_view and openai)
        self.stop_button.setVisible(self.task_running() or self.media_after_logs is not None)
        self.logbook_button.setVisible(flights_view)
        self.review_button.setVisible(flights_view)
        cleanup_view = self.cleanup_view_button.isChecked()
        self.delete_button.setVisible(not self.history_button.isChecked() and not cleanup_view)
        for w in (self.cleanup_days_combo, self.cleanup_noflight_check, self.auto_cleanup_check,
                  self.cleanup_delete_button):
            w.setVisible(cleanup_view)
        ticked = self.cleanup_ticked()
        size = sum(i["size"] for i in ticked)
        self.cleanup_delete_button.setText(f"Delete {len(ticked)} ({human_size(size)})" if ticked else "Delete ticked")
        self.cleanup_delete_button.setEnabled(bool(ticked) and not self.session_running() and not self.task_running())
        selection = self.flights_table if flights_view else self.pending_table if pending_view else \
            self.videos_table if videos_view else self.audio_table
        busy = self.session_running() or self.task_running()
        self.delete_button.setEnabled(bool(selection.selectionModel().selectedRows()) and not busy)

        flight = self.selected_flight() if flights_view else None
        self.review_button.setEnabled(bool(flight and flight["audio"]))
        self.missing_button.setVisible(flights_view)
        flights_selected = bool(self.flights_table.selectionModel().selectedRows())
        flights_busy = self.flights_thread is not None and self.flights_thread.is_alive() or \
            self.media_after_logs is not None
        self.logbook_button.setEnabled(configured and len(self.flights_table.selectionModel().selectedRows()) == 1)
        self.missing_button.setEnabled(configured and flights_selected and not flights_busy and not self.session_running())
        for w in (self.video_flights_button, self.video_full_button):
            w.setVisible(videos_view)
        for w in (self.margin_label, self.margin_spin):
            w.setVisible(videos_view or audio_view or flights_view)
        for w in (self.transcribe_button, self.with_audio_check, self.audio_flights_button, self.audio_full_button):
            w.setVisible(audio_view)
        audio_selected = bool(self.audio_table.selectionModel().selectedRows())
        audio_busy = self.audio_thread is not None and self.audio_thread.is_alive()
        can_transcribe = audio_selected and not audio_busy and not self.session_running()
        self.transcribe_button.setEnabled(can_transcribe)
        self.audio_flights_button.setEnabled(configured and can_transcribe)
        self.audio_full_button.setEnabled(configured and can_transcribe)
        videos_selected = bool(self.videos_table.selectionModel().selectedRows())
        busy = self.video_thread is not None and self.video_thread.is_alive()
        can_upload = configured and videos_selected and not busy and not self.session_running()
        self.video_flights_button.setEnabled(can_upload)
        self.video_full_button.setEnabled(can_upload)
        table = self.pending_table if pending_view else self.videos_table if videos_view else \
            self.audio_table if audio_view else self.flights_table if flights_view else \
            self.cleanup_table if self.cleanup_view_button.isChecked() else self.history_table
        n = len(table.selectionModel().selectedRows())
        self.selection_label.setText(f"{n} selected:" if n else "")
        selected = bool(self.pending_table.selectionModel().selectedRows())
        self.force_button.setEnabled(configured and selected and not self.pause_button.isChecked())
        self.ignore_button.setEnabled(configured and any(p["name"] in set(self.selected_names(self.pending_table))
                                                         for p in self.pending))
        self.ignore_all_button.setEnabled(configured and bool(self.pending))
        self.upload_button.setEnabled(configured and not self.pause_button.isChecked())
        self.pause_button.setEnabled(configured)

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
        self.summary_label.setToolTip(
            f"Server: {server or '-'}\nLogs folder: {LOGS_DIR}\n"
            f"Checks run when a session stops, after an SD log extraction, at start-up, when a waiting log "
            f"becomes ready and every {RETRY_INTERVAL // 60} minutes.")
        self.show_server_box()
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
