# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""The flights of this computer's logs with what was recorded around them, for the Flights view of the log upload.

A flight is found in the .data logs of the logs folder (not below it: the logs of this computer, with the same
clock as the PprzGCS videos and audio), like video_upload.find_flights, one row per flight (not merged). Per
flight: the state of its log on the server, the video segments and audio files around it (with the margin), their
transcripts, and what of them was uploaded. The flights found in a log are cached per log signature in
$PAPARAZZI_HOME/var/log_flights_cache.json, reading the .data logs is slow.
What the Flights view uploaded per flight is kept in the log upload state, "flights": {server: {flight key:
{"video": result, "transcript": result, "audio": result}}}.
"""
import json
import os
import threading
import time

import audio_upload as au
import log_upload as lu
import video_upload as vu

CACHE_FILE = os.path.join(lu.utils.PAPARAZZI_HOME, "var", "log_flights_cache.json")
_cache_lock = threading.Lock()


def aircraft_name(data, log):
    """The name of the aircraft which flew in the log: the .log lists every aircraft of the conf, the one sending
    the in-flight messages (by ac_id) is in the first lines of the .data."""
    try:
        fields = lu.flight_fields(log)
        with open(log, encoding="utf-8", errors="replace") as f:
            conf = ""
            for line in f:      # the conf is at the start, the rest is the telemetry definitions
                conf += line
                if "</conf>" in line:
                    break
            names = dict((i, n) for n, i in lu.re.findall(
                r'<aircraft\b[^>]*\bname="([^"]+)"[^>]*\bac_id="(\d+)"', conf))
        counts = {}
        with open(data, "rb") as f:
            for n, line in enumerate(f):
                parts = line.split()
                if len(parts) > 3 and parts[2] in fields:
                    counts[parts[1].decode()] = counts.get(parts[1].decode(), 0) + 1
                if n > 20000:
                    break
    except OSError:
        return ""
    ac = max(counts, key=counts.get) if counts else None
    return names.get(ac, f"ac {ac}" if ac else "")


def flight_key(f):
    return f"{f['log']}@{int(f['takeoff'])}"


def scan_flights(days=30, folder=None, cancel=None):
    """The flights of the .data logs of folder started in the last days (None: all), newest first, as dicts:
    log (name), data, aircraft, takeoff, landing, log_sig."""
    folder = folder or lu.LOGS_DIR
    since = time.time() - days * 86400 if days else 0
    with _cache_lock:
        try:
            with open(CACHE_FILE) as f:
                cache = json.load(f)
        except (OSError, ValueError):
            cache = {}
    changed = False
    flights = []
    for name in sorted(os.listdir(folder)) if os.path.isdir(folder) else ():
        m = vu.LOG_RE.match(name)
        if not m or (cancel is not None and cancel.is_set()):
            continue
        data = os.path.join(folder, name)
        log = data[:-5] + ".log"
        try:
            start = vu.parse_time(m.group(1))
            ds, ls = os.stat(data), os.stat(log)
        except (OSError, ValueError):
            continue
        if ds.st_mtime < since:
            continue
        sig = lu.signature(ds, ls)
        entry = cache.get(name)
        if not entry or entry.get("sig") != sig:
            entry = {"sig": sig, "aircraft": aircraft_name(data, log), "windows": vu.flight_windows(data, log, start)}
            cache[name] = entry
            changed = True
        for a, b in entry["windows"]:
            flights.append({"log": name, "data": data, "aircraft": entry["aircraft"], "takeoff": a, "landing": b,
                            "log_sig": sig})
    if changed:
        with _cache_lock:
            try:
                with open(CACHE_FILE + ".tmp", "w") as f:
                    json.dump(cache, f)
                os.replace(CACHE_FILE + ".tmp", CACHE_FILE)
            except OSError:
                pass
    flights.sort(key=lambda f: f["takeoff"], reverse=True)
    for f in flights:
        f["key"] = flight_key(f)
    return flights


def flight_results(server):
    with lu.STATE_LOCK:
        return lu.load_state().get("flights", {}).get(lu.server_key(server), {})


def record_flight(server, key, kind, result):
    def change(state):
        state.setdefault("flights", {}).setdefault(lu.server_key(server), {}).setdefault(key, {})[kind] = result
    lu.update_state(change)


def status(server, flights, margin):
    """Fill in per flight: log_state, videos (segment dicts), cameras, audio (file dicts), lines (transcript lines
    in the window, None when not all transcribed), and video_done, transcript_done, audio_done."""
    with lu.STATE_LOCK:
        state = lu.load_state()
    sk = lu.server_key(server)
    logs = state["servers"].get(sk, {})
    videos_done = state.get("videos", {}).get(sk, {})
    audio_done = state.get("audio", {}).get(sk, {})
    per_flight = state.get("flights", {}).get(sk, {})
    videos = [v for v in vu.scan_videos() if not v["recording"] and v["end"] - v["start"] >= 1]   # not empty ones
    audio = [a for a in au.scan_audio() if not a["recording"]]
    for f in flights:
        a, b = f["takeoff"] - margin, f["landing"] + margin
        entry = logs.get(f["log"])
        f["log_state"] = entry["result"] if entry and entry.get("sig") == f["log_sig"] else "Not uploaded"
        f["videos"] = [v for v in videos if v["end"] > a and v["start"] < b]
        f["cameras"] = sorted({v["label"] for v in f["videos"]})
        f["audio"] = [x for x in audio if x["end"] > a and x["start"] < b]
        transcribed = all(x["transcript"] for x in f["audio"])
        f["lines"] = sum(1 for x in f["audio"] for s in x["transcript"]["segments"] if a <= s["start"] < b) \
            if f["audio"] and transcribed else None
        edit = au.load_edit(f["key"]) if f["audio"] else None
        f["reviewed"] = edit is not None
        if edit:
            f["lines"] = len(au.included(edit["lines"]))
        mine = per_flight.get(f["key"], {})

        def files_done(files, done, need_audio=False):
            return bool(files) and all(
                done.get(x["name"], {}).get("sig") == x["sig"] and done[x["name"]]["result"] == "Uploaded"
                and (not need_audio or done[x["name"]].get("audio")) for x in files)
        f["video_done"] = mine.get("video") == "Uploaded" or files_done(f["videos"], videos_done)
        f["transcript_done"] = mine.get("transcript") == "Uploaded" or files_done(f["audio"], audio_done)
        if edit and edit.get("uploaded") != au.lines_hash(edit["lines"]):
            f["transcript_done"] = False    # reviewed after its upload
        f["audio_done"] = mine.get("audio") == "Uploaded" or files_done(f["audio"], audio_done, True)
    return flights


def upload_flight_media(server, key, flights, margin, kinds, settings, cancel=None, report=print, add_entry=None,
                        patience=3600, wait=30, max_wait=300):
    """Upload the kinds ("video", "transcript", "audio") which are missing for these flights (dicts from status).
    A flight the server does not know yet (its log just uploaded, the server busy parsing) is tried again after
    wait s, doubled each time up to max_wait, for up to patience s (stopped by cancel, e.g. a session start).
    Only flights whose log is on the server: the server creates the flight from the log, the media are linked to it."""
    with lu.STATE_LOCK:
        logs = lu.load_state()["servers"].get(lu.server_key(server), {})
    ready = []
    for f in flights:
        entry = logs.get(f["log"]) or {}
        if entry.get("result") in ("Uploaded", "On server"):
            ready.append(f)
        elif add_entry:
            add_entry(lu.new_entry(f["log"], "Waiting", "flight media not uploaded: its log is not on the server ("
                                   + (entry.get("result") or "not uploaded") + "), see the History"))
    if len(ready) < len(flights):
        report(f"Flights: {len(flights) - len(ready)} flight(s) skipped, their log is not on the server")
    flights = ready
    give_up = time.time() + patience
    while True:
        waiting = []
        for f in flights:
            if cancel is not None and cancel.is_set():
                return
            window = [(f["takeoff"], f["landing"])]
            if "video" in kinds and f["videos"] and not f["video_done"]:
                res = vu.upload_videos(server, key, {v["name"] for v in f["videos"]}, "flights", margin,
                                       cancel=cancel, report=report, add_entry=add_entry, windows=window)
                if res == "Uploaded":
                    record_flight(server, f["key"], "video", "Uploaded")
                    f["video_done"] = True
                elif res == "Waiting":
                    waiting.append(f)
            want_transcript = "transcript" in kinds and not f["transcript_done"]
            want_audio = "audio" in kinds and not f["audio_done"]
            if f["audio"] and (want_transcript or want_audio):
                edit = au.load_edit(f["key"])
                res = au.upload_audio(server, key, {x["name"] for x in f["audio"]}, "flights", margin, settings,
                                      with_audio=want_audio, cancel=cancel, report=report, add_entry=add_entry,
                                      windows=window, transcript=want_transcript or not f["transcript_done"],
                                      lines=edit["lines"] if edit else None)
                if res == "Uploaded":
                    record_flight(server, f["key"], "transcript", "Uploaded")
                    if edit:
                        au.save_edit(f["key"], edit["lines"], au.lines_hash(edit["lines"]))
                    f["transcript_done"] = True
                    if want_audio:
                        record_flight(server, f["key"], "audio", "Uploaded")
                        f["audio_done"] = True
                elif res == "Waiting":
                    waiting.append(f)
        if not waiting or time.time() + wait > give_up:
            return
        flights = list({f["key"]: f for f in waiting}.values())
        report(f"Flights: {len(flights)} flight(s) not on the server yet (still parsing?), trying again at "
               f"{time.strftime('%H:%M:%S', time.localtime(time.time() + wait))}...")
        for _ in range(int(wait)):
            if cancel is not None and cancel.is_set():
                return
            time.sleep(1)
        wait = min(wait * 2, max_wait)


def missing(f, kinds):
    """The kinds still to upload for a flight (dict from status)."""
    return {k for k in kinds if (k == "video" and f["videos"] and not f["video_done"])
            or (k == "transcript" and f["audio"] and not f["transcript_done"])
            or (k == "audio" and f["audio"] and not f["audio_done"])}


def auto_flights(server, since, margin, kinds):
    """The flights which took off after since, whose log is on the server, still missing one of kinds."""
    days = int((time.time() - since) / 86400) + 2
    flights = status(server, [f for f in scan_flights(days) if f["takeoff"] >= since], margin)
    return [f for f in flights if f["log_state"] in ("Uploaded", "On server") and missing(f, kinds)]


def logbook_url(server, key, f):
    """The logbook page of the flight, None when the server does not know it."""
    client = lu.Client(server, key, timeout=20)
    targets, _ = vu.match(client, [{"start": f["takeoff"], "end": f["landing"]}])
    found = targets[0] if targets else []
    if not found:
        return None
    base = server.rstrip("/") if "//" in server else "https://" + server.rstrip("/")
    return f"{base}/flight/{found[0]['id']}"
