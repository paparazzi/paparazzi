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
Its Videos view uploads the videos recorded by PprzGCS on request, cut per flight or in full (video_upload.py).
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
from PyQt5.QtGui import QBrush, QColor
from PyQt5.QtWidgets import QWidget, QTableWidgetItem, QHeaderView
import utils
from generated.ui_log_upload import Ui_LogUpload

LOGS_DIR = os.path.join(utils.PAPARAZZI_HOME, "var", "logs")
STATE_FILE = os.path.join(utils.PAPARAZZI_HOME, "var", "log_upload_state.json")
CHUNK = 1 << 20
QUIET_TIME = 60 * 60            # seconds without changes before a log from outside a session is complete
RETRY_INTERVAL = 60 * 60        # seconds between automatic runs, to retry when the server was not reachable
SESSION_STOP_DELAY = 5          # seconds after a session stopped before uploading its logs
HISTORY_SIZE = 200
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


def scan_pending(server, sessions=(), finished={}, folder=LOGS_DIR):
    """The pairs below folder which were not handled for this server yet, as dicts with
    name, data, log, sig, size, mtime, complete (finished recording) and simulated (recorded during
    a simulation or replay session)."""
    with STATE_LOCK:
        state = load_state()
    handled = state["servers"].get(server_key(server), {})
    sim_sessions = state["sim_sessions"]
    now = time.time()
    pending = []
    for name, data, log, ds, ls in find_pairs(folder) if os.path.isdir(folder) else ():
        sig = signature(ds, ls)
        if handled.get(name, {}).get("sig") == sig:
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
    return f"{n / 1e6:.1f} MB" if n >= 1e5 else f"{n / 1e3:.0f} kB"


class LogUploadWidget(QWidget, Ui_LogUpload):
    """Utilities tab which uploads new logs in a background thread when a server URL and API key
    are set, and shows the pending logs and what happened."""
    status = QtCore.pyqtSignal(str)
    recorded = QtCore.pyqtSignal(list)
    blocked = QtCore.pyqtSignal(str)
    done = QtCore.pyqtSignal()
    videos_done = QtCore.pyqtSignal()

    def __init__(self, parent=None):
        QWidget.__init__(self, parent=parent)
        self.setupUi(self)
        self.timer = QtCore.QTimer(self)
        self.ready_timer = QtCore.QTimer(self)    # run when a waiting log becomes unchanged for QUIET_TIME
        self.ready_timer.setSingleShot(True)
        for table, stretch in ((self.history_table, 3), (self.pending_table, 4), (self.videos_table, 4)):
            header = table.horizontalHeader()
            for col in range(stretch):
                header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        self.thread = None
        self.video_thread = None
        self.videos = []
        self.rerun = False
        self.cancel = threading.Event()
        self.session = None
        self.session_start = None
        self.session_simulated = False
        self.sessions = []
        self.finished = {}     # real .data path: signature it is complete with (None: any)
        self.forced = {}       # real .data path: signature it is uploaded with even without a flight
        self.pending = []
        self.problem = ""
        self.connection = ""    # result of the last server check: "" (not checked yet), "ok" or the problem
        self.last_status = ""
        self.help_label.setStyleSheet(f"color: {STATE_GREY}")
        self.help_label.setText(
            f"Logs recorded in a session of this Center are uploaded when the session stops, SD logs after the "
            f"extraction; other logs after {QUIET_TIME // 60} min without changes. Logs without a flight and "
            f"logs of simulation or replay sessions are skipped. Select logs and press \"Upload selected\" to upload them earlier, also without a flight.")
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
        self.force_button.clicked.connect(self.force_selected)
        self.ignore_button.clicked.connect(self.ignore_selected)
        self.ignore_all_button.clicked.connect(self.ignore_all)
        self.requeue_button.clicked.connect(self.requeue_selected)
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

    def save_settings(self):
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

    def handle_status(self, text):
        self.last_status = text
        self.update_summary()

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
        server, _ = self.settings()
        self.pending = scan_pending(server, self.sessions, self.finished) if server else []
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
        for p in sorted(self.pending, key=lambda p: p["name"], reverse=True):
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

    def update_pending_status(self):
        by_name = {p["name"]: p for p in self.pending}
        next_check, failures = self.next_check(), self.last_failure
        for row in range(self.pending_table.rowCount()):
            p = by_name[self.pending_table.item(row, 0).text()]
            state, when, why = self.pending_status(p, next_check, failures)
            for col, text in ((3, state), (4, when)):
                item = QTableWidgetItem(text)
                item.setToolTip(why)
                if col == 3:
                    item.setForeground(QBrush(QColor(STATE_COLORS.get(state, STATE_GREY))))
                self.pending_table.setItem(row, col, item)
        n = len(self.pending)
        self.pending_button.setText(f"Pending ({n})" if n else "Pending")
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
        also when they have no flight."""
        names = set(self.selected_names(self.pending_table))
        for p in self.pending:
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

    def requeue_selected(self):
        server, _ = self.settings()
        names = [n for n in dict.fromkeys(self.selected_names(self.history_table)) if n]
        entries = requeue_logs(server, names)
        for entry in entries:
            self.add_entry(entry)
        self.refresh_pending()
        requeued = {entry[1] for entry in entries}
        for p in self.pending:
            if p["name"] in requeued:
                self.forced[os.path.realpath(p["data"])] = p["sig"]     # also without a flight
        self.start()

    # --- videos

    def save_margin(self, value):
        settings = utils.get_settings()
        settings.setValue("log_upload/video_margin", value)
        settings.sync()

    def refresh_videos(self):
        import video_upload as vu
        server, _ = self.settings()
        done = vu.handled(server) if server else {}
        self.videos = vu.scan_videos()
        flights = {}
        if self.videos:
            found = vu.find_flights(min(v["start"] for v in self.videos), max(v["end"] for v in self.videos))
            for v in self.videos:
                flights[v["name"]] = sum(1 for a, b in found if b >= v["start"] and a <= v["end"])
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
                vu.upload_videos(server, key, names, mode, margin, cancel=self.cancel,
                                 report=self.status.emit, add_entry=self.recorded.emit)
            except Exception as e:     # not to lose the thread silently
                self.status.emit(f"Video upload: failed, {e}")
            finally:
                self.videos_done.emit()

        self.cancel.clear()
        self.video_thread = threading.Thread(target=run, daemon=True)
        self.video_thread.start()
        self.update_buttons()

    def handle_videos_done(self):
        self.refresh_videos()

    # --- view

    def show_view(self, *_):
        if self.videos_button.isChecked():
            self.views.setCurrentWidget(self.videos_page)
            self.refresh_videos()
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
        self.requeue_button.setVisible(self.history_button.isChecked())
        for w in (self.margin_label, self.margin_spin, self.video_flights_button, self.video_full_button):
            w.setVisible(videos_view)
        videos_selected = bool(self.videos_table.selectionModel().selectedRows())
        busy = self.video_thread is not None and self.video_thread.is_alive()
        can_upload = configured and videos_selected and not busy and not self.session_running()
        self.video_flights_button.setEnabled(can_upload)
        self.video_full_button.setEnabled(can_upload)
        table = self.pending_table if pending_view else self.videos_table if videos_view else self.history_table
        n = len(table.selectionModel().selectedRows())
        self.selection_label.setText(f"{n} selected:" if n else "")
        selected = bool(self.pending_table.selectionModel().selectedRows())
        self.force_button.setEnabled(configured and selected and not self.pause_button.isChecked())
        self.ignore_button.setEnabled(configured and selected)
        self.ignore_all_button.setEnabled(configured and bool(self.pending))
        ignored = [i for i in self.history_table.selectionModel().selectedRows()
                   if self.history_table.item(i.row(), 2).text() in REQUEUE_RESULTS]
        self.requeue_button.setEnabled(configured and bool(ignored))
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
            parts = [f"<b>● {state}</b>"]
            if last and last != "paused" and not last.startswith("waiting for the session"):
                parts.append(last)
            n = len(self.pending)
            parts.append(f"{n} pending ({human_size(sum(p['size'] for p in self.pending))})" if n
                         else "nothing pending")
            next_check = self.next_check()
            if next_check and not self.uploading():
                parts.append(f"next check {time.strftime('%H:%M', time.localtime(next_check))}")
            text = " · ".join(parts)
            if self.connection == "ok":
                self.connection_label.setText(f"<span style='color:{STATE_COLORS['Ready']}'>✔ connected</span>")
            elif self.connection:
                short = self.connection.split(":")[0]
                self.connection_label.setText(f"<span style='color:{STATE_COLORS['Failed']}'>✖ {short}</span>")
            else:
                self.connection_label.setText("")
            self.connection_label.setToolTip(self.connection if self.connection != "ok" else f"Connected to {server}")
        self.summary_label.setText(text)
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
