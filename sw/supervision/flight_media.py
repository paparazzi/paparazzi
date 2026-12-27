# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""The flights of this computer's logs with what was recorded around them, for the Flights view of the log upload.

A flight is found in the ground station logs (the .data logs of the logs folder, recorded by this computer) and in
the SD logs extracted below it (named ..._SD.data, with the time of their GPS). The ground and SD logs of the same
aircraft (ac_id) whose flights overlap are one flight, like the logbook joins them; an SD log without GPS time
(..._SD_no_GPS) has no usable time and is not listed. Per flight: the state of each of its logs on the server,
the video segments and audio files around it (with the margin), their transcripts, and what of them was uploaded.
The flights found in a log are cached per log signature in $PAPARAZZI_HOME/var/log_flights_cache.json, reading the
.data logs is slow.
What the Flights view uploaded per flight is kept in the log upload state, "flights": {server: {flight key:
{"video": result, "transcript": result, "audio": result}}}.
"""
import json
import os
import re
import threading
import time

import audio_upload as au
import log_upload as lu
import video_upload as vu

CACHE_FILE = os.path.join(lu.utils.PAPARAZZI_HOME, "var", "log_flights_cache.json")
SD_RE = re.compile(r"^(\d\d_\d\d_\d\d__\d\d_\d\d_\d\d)_SD(?!.*no_GPS).*\.data$")
LOG_OK = ("Uploaded", "On server")
SOURCES = {"ground": "ground", "sd": "SD"}
_cache_lock = threading.Lock()


def aircraft(data, log):
    """(name, ac_id) of the aircraft which flew in the log: the .log of the ground station lists every aircraft of
    the conf, the one of an SD log only its airframe; the one sending the in-flight messages is in the first lines
    of the .data."""
    try:
        fields = lu.flight_fields(log)
        with open(log, encoding="utf-8", errors="replace") as f:
            conf = ""
            for line in f:      # the conf is at the start, the rest is the telemetry definitions
                conf += line
                if "</conf>" in line:
                    break
        names = dict((i, n) for n, i in re.findall(r'<aircraft\b[^>]*\bname="([^"]+)"[^>]*\bac_id="(\d+)"', conf))
        airframe = re.search(r'<airframe\b[^>]*\bname="([^"]+)"', conf)
        counts = {}
        with open(data, "rb") as f:
            for n, line in enumerate(f):
                parts = line.split()
                if len(parts) > 3 and parts[2] in fields:
                    counts[parts[1].decode()] = counts.get(parts[1].decode(), 0) + 1
                if n > 20000:
                    break
    except OSError:
        return "", None
    ac = max(counts, key=counts.get) if counts else None
    name = names.get(ac) or (airframe.group(1) if airframe and not names else "") or (f"ac {ac}" if ac else "")
    return name, ac


def log_source(name):
    """("ground" or "sd", start time text) of a .data log by its file name, (None, None) for other logs."""
    m = vu.LOG_RE.match(name)
    if m:
        return "ground", m.group(1)
    m = SD_RE.match(name)
    return ("sd", m.group(1)) if m else (None, None)


def flight_key(f):
    return f"{f['log']}@{int(f['takeoff'])}"


def scan_flights(days=30, folder=None, cancel=None):
    """The flights of the ground and SD logs below folder started in the last days (None: all), newest first, as
    dicts: aircraft, takeoff, landing, logs (per log: source, log (name), data, log_sig, takeoff, landing) and of
    its main log (the ground log, else the SD log) log, data, log_sig."""
    folder = folder or lu.LOGS_DIR
    since = time.time() - days * 86400 if days else 0
    with _cache_lock:
        try:
            with open(CACHE_FILE) as f:
                cache = json.load(f)
        except (OSError, ValueError):
            cache = {}
    changed = False
    parts = []      # a flight in one log
    for name, data, log, ds, ls in lu.find_pairs(folder) if os.path.isdir(folder) else ():
        if cancel is not None and cancel.is_set():
            break
        source, started = log_source(os.path.basename(name))
        if source is None or ds.st_mtime < since:
            continue
        try:
            start = vu.parse_time(started)
        except ValueError:
            continue
        sig = lu.signature(ds, ls)
        entry = cache.get(name)
        if not entry or entry.get("sig") != sig or "ac_id" not in entry:
            ac, ac_id = aircraft(data, log)
            entry = {"sig": sig, "aircraft": ac, "ac_id": ac_id, "windows": vu.flight_windows(data, log, start)}
            cache[name] = entry
            changed = True
        for a, b in entry["windows"]:
            parts.append({"source": source, "log": name, "data": data, "log_sig": sig, "takeoff": a, "landing": b,
                          "aircraft": entry["aircraft"], "ac_id": entry["ac_id"]})
    if changed:
        with _cache_lock:
            try:
                with open(CACHE_FILE + ".tmp", "w") as f:
                    json.dump(cache, f)
                os.replace(CACHE_FILE + ".tmp", CACHE_FILE)
            except OSError:
                pass
    flights = join(parts)
    return sorted(flights, key=lambda f: f["takeoff"], reverse=True)


def join(parts):
    """One flight per group of flights of the same aircraft which overlap, in its ground and SD logs (one long
    flight in the SD log joins the two flights the ground log splits it in), with each log once."""
    flights = []
    for p in sorted(parts, key=lambda p: p["takeoff"]):
        same = next((f for f in flights if f["ac_id"] == p["ac_id"] and p["takeoff"] < f["landing"]), None)
        if same is None:
            flights.append({"aircraft": p["aircraft"], "ac_id": p["ac_id"], "takeoff": p["takeoff"],
                            "landing": p["landing"], "logs": [p]})
            continue
        if p["log"] not in {x["log"] for x in same["logs"]}:
            same["logs"].append(p)
        same["landing"] = max(same["landing"], p["landing"])
    for f in flights:
        f["logs"].sort(key=lambda p: p["source"] != "ground")       # the ground log first
        main = f["logs"][0]
        f.update(log=main["log"], data=main["data"], log_sig=main["log_sig"], aircraft=main["aircraft"])
        f["key"] = flight_key(main)     # of its main log: it stays when the SD log is extracted later
    return flights


def flight_results(server):
    with lu.STATE_LOCK:
        return lu.load_state().get("flights", {}).get(lu.server_key(server), {})


def record_flight(server, key, kind, result, files=None):
    """Remember the result of kind for the flight, with the files ({name: sig}) it was made from."""
    def change(state):
        mine = state.setdefault("flights", {}).setdefault(lu.server_key(server), {}).setdefault(key, {})
        mine[kind] = result
        if files is not None:
            mine[kind + "_files"] = files
    lu.update_state(change)


def flight_done(mine, kind, files):
    """(done, names): whether the flight's record of kind covers these files (dicts with name and sig), and the
    names of those it lists unchanged. A file it does not list (a segment found after the upload: another camera,
    copied in later, still being recorded then) is not covered. Records from before the lists were kept count
    as done, but cover no file (Clean up does not delete files for them)."""
    if mine.get(kind) != "Uploaded":
        return False, set()
    listed = mine.get(kind + "_files")
    if listed is None:
        return True, set()
    names = {x["name"] for x in files if listed.get(x["name"]) == x["sig"]}
    return len(names) == len(files), names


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
        for p in f["logs"]:
            entry = logs.get(p["log"])
            p["state"] = entry["result"] if entry and entry.get("sig") == p["log_sig"] else "Not uploaded"
        # log_state: all its logs on the server, else the first missing; on_server: the server knows the flight
        f["log_state"] = next((p["state"] for p in f["logs"] if p["state"] not in LOG_OK), "On server")
        f["on_server"] = any(p["state"] in LOG_OK for p in f["logs"])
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
        video_done, f["video_covered"] = flight_done(mine, "video", f["videos"])
        f["video_done"] = video_done or files_done(f["videos"], videos_done)
        f["transcript_done"] = mine.get("transcript") == "Uploaded" or files_done(f["audio"], audio_done)
        if edit and edit.get("uploaded") != au.lines_hash(edit["lines"]):
            f["transcript_done"] = False    # reviewed after its upload
        audio_done_here, f["audio_covered"] = flight_done(mine, "audio", f["audio"])
        f["audio_done"] = audio_done_here or files_done(f["audio"], audio_done, True)
    return flights


def upload_flight_media(server, key, flights, margin, kinds, settings, cancel=None, report=print, add_entry=None,
                        patience=3600, wait=30, max_wait=300, review=False):
    """Upload the kinds ("video", "transcript", "audio") which are missing for these flights (dicts from status).
    A flight the server does not know yet (its log just uploaded, the server busy parsing) is tried again after
    wait s, doubled each time up to max_wait, for up to patience s (stopped by cancel, e.g. a session start).
    Only flights whose log is on the server: the server creates the flight from the log, the media are linked to it.
    review: a transcript is uploaded only once reviewed; the others are transcribed, ready for the review."""
    with lu.STATE_LOCK:
        logs = lu.load_state()["servers"].get(lu.server_key(server), {})
    ready = []
    for f in flights:
        results = [(logs.get(p["log"]) or {}).get("result") for p in f["logs"]]
        if any(r in LOG_OK for r in results):
            ready.append(f)
        elif add_entry:
            add_entry(lu.new_entry(f["log"], "Waiting", "flight media not uploaded: no log of the flight is on the "
                                   "server (" + (results[0] or "not uploaded") + "), see the History"))
    if len(ready) < len(flights):
        report(f"Flights: {len(flights) - len(ready)} flight(s) skipped, none of their logs is on the server")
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
                    record_flight(server, f["key"], "video", "Uploaded", {v["name"]: v["sig"] for v in f["videos"]})
                    f["video_done"] = True
                    f["video_covered"] = {v["name"] for v in f["videos"]}
                elif res == "Waiting":
                    waiting.append(f)
            want_transcript = "transcript" in kinds and not f["transcript_done"]
            hold = review and f["audio"] and au.load_edit(f["key"]) is None     # waits for its review
            if want_transcript and hold:
                au.transcribe_files(f["audio"], settings, cancel, report)
                want_transcript = False
            want_audio = "audio" in kinds and not f["audio_done"]
            if f["audio"] and (want_transcript or want_audio):
                edit = au.load_edit(f["key"])
                res = au.upload_audio(server, key, {x["name"] for x in f["audio"]}, "flights", margin, settings,
                                      with_audio=want_audio, cancel=cancel, report=report, add_entry=add_entry,
                                      windows=window,
                                      transcript=want_transcript or not (f["transcript_done"] or hold),
                                      lines=edit["lines"] if edit else None)
                if res == "Uploaded":
                    if not hold:
                        record_flight(server, f["key"], "transcript", "Uploaded")
                        if edit:
                            au.save_edit(f["key"], edit["lines"], au.lines_hash(edit["lines"]))
                        f["transcript_done"] = True
                    if want_audio:
                        record_flight(server, f["key"], "audio", "Uploaded", {x["name"]: x["sig"] for x in f["audio"]})
                        f["audio_done"] = True
                        f["audio_covered"] = {x["name"] for x in f["audio"]}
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
    return [f for f in flights if f["on_server"] and missing(f, kinds)]


def logbook_url(server, key, f):
    """The logbook page of the flight, None when the server does not know it."""
    client = lu.Client(server, key, timeout=20)
    targets, _ = vu.match(client, [{"start": f["takeoff"], "end": f["landing"]}])
    found = targets[0] if targets else []
    if not found:
        return None
    base = server.rstrip("/") if "//" in server else "https://" + server.rstrip("/")
    return f"{base}/flight/{found[0]['id']}"
