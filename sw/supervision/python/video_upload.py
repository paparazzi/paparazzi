# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Upload the videos PprzGCS records (var/logs/video) to the log server as attachments of the flights.

PprzGCS writes a camera's recording in segments named <yy_mm_dd__HH_MM_SS>__video__<label>.mkv (local time of
the segment start). "Per flight" finds the flights in the .data logs of the same computer (same clock as the
video names), cuts each flight with a margin before and after from the segments (joined when a flight spans two)
and uploads every clip, linked to the flight(s) the server finds for its time (POST /api/attachments/match).
"Full" uploads the files as they are, linked to every flight they overlap. The clips and files are sent as .mp4
(the stream copied, not encoded again) so the logbook plays them in the browser.
A segment starts at its own creation_time (UTC, to the millisecond; the name has whole seconds), unless that is
missing or far from the name. Each upload keeps the name pattern (its start, whole seconds) and carries its exact
start in its comment, "start_unix_time=<s.mmm>" (as PprzGCS tags its audio), after the comment of the recording
(recorder, camera, ...). Its creation_time has the start as well, but MP4 keeps it in whole seconds.
Without encoding, a clip can only start at a keyframe: the start is taken from the keyframe the clip starts at.
Joined segments keep the time between them (PprzGCS starts the next segment a little after the previous one
ends): the last frame before it is shown longer.
A flight the server does not know yet (log not uploaded or not parsed) is not uploaded: try again later.
What was uploaded is remembered per server in the log upload state file, "videos": {file name: result}.
"""
import json
import os
import re
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from urllib.parse import quote

import log_upload as lu

VIDEO_DIR = os.path.join(lu.LOGS_DIR, "video")
NAME_RE = re.compile(r"^(\d\d_\d\d_\d\d__\d\d_\d\d_\d\d)__video__(.+)\.(mkv|mp4)$")
LOG_RE = re.compile(r"^(\d\d_\d\d_\d\d__\d\d_\d\d_\d\d)\.data$")
TIME_FMT = "%y_%m_%d__%H_%M_%S"
DEFAULT_MARGIN = 30         # seconds of video kept before takeoff and after landing
FLIGHT_GAP = 10             # seconds without in-flight messages which end a flight
CONTIGUOUS = 5              # seconds between a segment's end and the next one's start to join them
RECORDING_QUIET = 30        # seconds without changes before a file is no longer being recorded
NAME_SLACK = 5              # seconds the creation_time may differ from the name before it is not trusted
CATEGORY = "Media"


def parse_time(stamp):
    return time.mktime(time.strptime(stamp, TIME_FMT))


def utc_time(value):
    """Seconds since the epoch of an ffprobe creation_time (2026-12-14T10:47:05.123456Z), None when unreadable."""
    try:
        when = datetime.fromisoformat(str(value).strip().replace("Z", "+00:00"))
    except ValueError:
        return None
    return (when if when.tzinfo else when.replace(tzinfo=timezone.utc)).timestamp()


def probe_duration(path):
    """{"duration", "codec", "created", "t0", "comment"} from ffprobe: duration in seconds, None when unknown
    (e.g. a file still being written); created the creation_time in seconds since the epoch, None without one;
    t0 the timestamp of its start (the concat demuxer cuts at timestamps); comment the recording's comment."""
    info = {"duration": None, "codec": "", "created": None, "t0": 0.0, "comment": ""}
    try:
        out = subprocess.run(["ffprobe", "-v", "error", "-show_entries",
                              "format=duration,start_time:format_tags=creation_time,comment:stream=codec_name",
                              "-select_streams", "v:0", "-of", "json", path],
                             capture_output=True, text=True, timeout=30).stdout
        probe = json.loads(out or "{}")
        fmt = probe.get("format", {})
        tags = {k.lower(): v for k, v in fmt.get("tags", {}).items()}
        info["created"] = utc_time(tags.get("creation_time", ""))
        info["comment"] = tags.get("comment", "")
        info["codec"] = (probe.get("streams") or [{}])[0].get("codec_name", "")
        info["t0"] = float(fmt.get("start_time") or 0)
        info["duration"] = float(fmt.get("duration"))
    except (OSError, ValueError, TypeError, subprocess.TimeoutExpired):
        pass
    return info


def keyframe_before(path, offset, t0=0.0):
    """The offset (seconds from the start of the file) of the last keyframe at or before offset, None when
    unknown. A copied stream can only start there."""
    try:
        out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                              "packet=pts_time,flags", "-read_intervals",
                              f"{t0 + max(offset - 30, 0):.3f}%{t0 + offset + 0.001:.3f}", "-of", "csv=p=0", path],
                             capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    found = None
    for line in out.splitlines():
        pts, _, flags = line.partition(",")
        try:
            t = float(pts) - t0
        except ValueError:
            continue
        if "K" in flags and t <= offset + 0.0005 and (found is None or t > found):
            found = t
    return found


_probe_cache = {}


def scan_videos(folder=VIDEO_DIR):
    """The video segments as dicts: name, path, label, start, end, size, mtime, codec, recording."""
    videos = []
    now = time.time()
    for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else ():
        m = NAME_RE.match(f)
        if not m:
            continue
        path = os.path.join(folder, f)
        try:
            st = os.stat(path)
            start = parse_time(m.group(1))
        except (OSError, ValueError):
            continue
        recording = now - st.st_mtime < RECORDING_QUIET
        key = (path, st.st_size, st.st_mtime_ns)
        if key not in _probe_cache and not recording:
            _probe_cache[key] = probe_duration(path)
        info = _probe_cache.get(key) or {}
        duration, created = info.get("duration"), info.get("created")
        if created is not None and abs(created - start) <= NAME_SLACK:
            start = created     # the exact start (older recordings without it: the name)
        if duration is None:
            duration = max(st.st_mtime - start, 0)   # still recording, or unreadable: until its last change
        videos.append({"name": f, "path": path, "label": m.group(2), "start": start, "end": start + duration,
                       "size": st.st_size, "mtime": st.st_mtime, "codec": info.get("codec", ""),
                       "t0": info.get("t0", 0.0), "comment": info.get("comment", ""), "recording": recording,
                       "sig": [st.st_size, st.st_mtime_ns]})
    return videos


def runs(videos):
    """The segments grouped per camera label in runs of contiguous segments (one recording)."""
    by_label = {}
    for v in sorted(videos, key=lambda v: v["start"]):
        groups = by_label.setdefault(v["label"], [])
        if groups and abs(v["start"] - groups[-1][-1]["end"]) <= CONTIGUOUS:
            groups[-1].append(v)
        else:
            groups.append([v])
    return [r for groups in by_label.values() for r in groups]


def flight_windows(data, log, start):
    """[(takeoff, landing)] in seconds since the epoch of the flights in a .data log started at start.
    In flight while ROTORCRAFT_STATUS ap_in_flight is not 0, or while NAVIGATION/BAT flight_time increases."""
    try:
        fields = lu.flight_fields(log)
    except OSError:
        return []
    if not fields:
        return []
    windows = []
    last = {}
    with open(data, "rb") as f:
        for line in f:
            parts = line.split()
            if len(parts) <= 3 or parts[2] not in fields:
                continue
            i = fields[parts[2]]
            try:
                t, value = float(parts[0]), float(parts[i])
            except (ValueError, IndexError):
                continue
            key = (parts[1], parts[2])
            if parts[2] == b"ROTORCRAFT_STATUS":
                flying = value != 0
            else:
                flying = key in last and value > last[key]
            last[key] = value
            if not flying:
                continue
            if windows and t - windows[-1][1] <= FLIGHT_GAP:
                windows[-1][1] = t
            else:
                windows.append([t, t])
    return [(start + a, start + b) for a, b in windows]


def find_flights(first, last, folder=lu.LOGS_DIR):
    """The flights between first and last (seconds since the epoch) in the .data logs of folder (not below it:
    the logs of this computer, with the same clock as the videos)."""
    flights = []
    for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else ():
        m = LOG_RE.match(f)
        if not m:
            continue
        data = os.path.join(folder, f)
        log = data[:-5] + ".log"
        try:
            start = parse_time(m.group(1))
            end = os.stat(data).st_mtime
        except (OSError, ValueError):
            continue
        if end < first or start > last or not os.path.exists(log):
            continue
        flights += [w for w in flight_windows(data, log, start) if w[1] >= first and w[0] <= last]
    return sorted(flights)


def merge(windows, margin):
    """The windows widened by margin, overlapping ones joined."""
    merged = []
    for a, b in sorted(windows):
        a, b = a - margin, b + margin
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def iso(t):
    return datetime.fromtimestamp(t).astimezone().isoformat(timespec="seconds")


def clip_name(label, start):
    return f"{time.strftime(TIME_FMT, time.localtime(start))}__video__{label}.mp4"


def plan(selected, all_videos, mode, margin, folder=lu.LOGS_DIR, flights=None):
    """What to upload for the selected segments: [{"name", "label", "start", "end", "parts": [(segment,
    offset, length)], "sources": [segment names]}]. mode "flights": a clip per flight (with margin) of every
    camera run a selected segment is in; "full": every selected segment as it is."""
    if mode == "full":
        return [{"name": os.path.splitext(v["name"])[0] + ".mp4", "label": v["label"], "start": v["start"],
                 "end": v["end"], "parts": [(v, 0, None)], "sources": [v["name"]]} for v in selected]
    names = {v["name"] for v in selected}
    clips = []
    for run in runs(all_videos):
        if not any(v["name"] in names for v in run):
            continue
        first, last = run[0]["start"], run[-1]["end"]
        found = find_flights(first, last, folder) if flights is None else \
            [w for w in flights if w[1] >= first and w[0] <= last]     # known (Flights view)
        for a, b in merge(found, margin):
            a, b = max(a, first), min(b, last)
            if b - a < 1:
                continue
            parts = [(v, max(a - v["start"], 0), min(b, v["end"]) - max(a, v["start"]))
                     for v in run if v["end"] > a and v["start"] < b]
            if not any(p[0]["name"] in names for p in parts):
                continue        # a flight in a segment which was not selected
            clips.append({"name": clip_name(run[0]["label"], a), "label": run[0]["label"], "start": a, "end": b,
                          "parts": parts, "sources": [p[0]["name"] for p in parts]})
    return clips


def start_tags(start, comment=""):
    """ffmpeg arguments which store the exact start (seconds since the epoch) in the .mp4, after the comment of
    the recording (without an earlier start_unix_time)."""
    utc = datetime.fromtimestamp(start, timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")
    kept = " ".join(w for w in (comment or "").split() if not w.startswith("start_unix_time="))
    tag = f"start_unix_time={start:.3f}"
    return ["-metadata", f"comment={kept} {tag}" if kept else f"comment={tag}", "-metadata", f"creation_time={utc}"]


def make_clip(clip, out_dir):
    """Cut (or copy) the clip to an .mp4 in out_dir without encoding again, tagged with its exact start (the
    first segment's start plus the cut); returns its path."""
    out = os.path.join(out_dir, clip["name"])
    parts = clip["parts"]
    args = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y"]
    first, cut = parts[0][0], parts[0][1]
    if len(parts) == 1:
        v, offset, length = parts[0]
        if offset > 0:
            args += ["-ss", f"{offset:.3f}"]    # an edit list in the .mp4 starts it at offset exactly
        args += ["-i", v["path"]]
        if length is not None:
            args += ["-t", f"{length:.3f}"]
    else:
        if cut > 0:
            # the concat demuxer copies from the keyframe at or before the inpoint: cut there, so the tag is right
            key = keyframe_before(first["path"], cut, first.get("t0", 0.0))
            if key is not None:
                cut = max(key, 0.0)
        listing = os.path.join(out_dir, "concat.txt")
        with open(listing, "w") as f:
            # cut by the list (-ss on a concat input keeps what is before it when the stream is copied)
            for i, (v, offset, length) in enumerate(parts):
                t0 = v.get("t0", 0.0)       # inpoint, outpoint: timestamps of the file
                if i == 0:
                    length, offset = length + offset - cut, cut
                f.write("file '" + v["path"].replace("'", r"'\''") + "'\n")
                if offset > 0:
                    f.write(f"inpoint {t0 + offset:.3f}\n")
                if offset + length < v["end"] - v["start"] - 0.5:
                    f.write(f"outpoint {t0 + offset + length:.3f}\n")
                elif i + 1 < len(parts) and parts[i + 1][0]["start"] > v["end"]:
                    # the next segment starts later than this one ends: keep that time between them
                    f.write(f"duration {parts[i + 1][0]['start'] - v['start'] - offset:.3f}\n")
        args += ["-f", "concat", "-safe", "0", "-i", listing]
    args += ["-map", "0:v:0", "-c", "copy", "-movflags", "+faststart"]
    args += start_tags(first["start"] + cut, first.get("comment", ""))
    if parts[0][0].get("codec") == "hevc":
        args += ["-tag:v", "hvc1"]      # plays in more browsers
    args.append(out)
    r = subprocess.run(args, capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(out):
        raise RuntimeError(f"ffmpeg: {(r.stderr or 'failed').strip().splitlines()[-1]}")
    return out


def match(client, clips):
    """The flight targets (dicts with kind, id, label) the server finds for each clip's time, and the categories."""
    body = json.dumps({"times": [{"start": iso(c["start"]), "end": iso(c["end"])} for c in clips]}).encode()
    res = client.request("POST", "/api/attachments/match", body, {"Content-Type": "application/json"})
    targets = []
    for m in res.get("matches") or []:
        found = (m or {}).get("flights") or ([m["flight"]] if m and m.get("flight") else [])
        targets.append([{"kind": "flight", "id": t["id"], "label": t.get("label", "")} for t in found if t])
    return targets, res.get("categories") or []


def upload_attachment(client, path, filename, description, targets, category=None):
    meta = {"filename": filename, "description": description,
            "targets": [{"kind": t["kind"], "id": t["id"]} for t in targets]}
    if category:
        meta["category"] = category

    def body():
        with open(path, "rb") as f:
            while block := f.read(lu.CHUNK):
                yield block
    headers = {"Content-Type": "application/octet-stream", "Content-Length": str(os.path.getsize(path)),
               "X-Attachment-Metadata": quote(json.dumps(meta))}
    return client.request("POST", "/api/attachments", body(), headers)


def overlaps(clip, windows):
    return windows is None or any(clip["end"] > a and clip["start"] < b for a, b in windows)


def handled(server):
    with lu.STATE_LOCK:
        return lu.load_state().get("videos", {}).get(lu.server_key(server), {})


def record(server, names, sig_of, result, details):
    """Remember the result for these segment names and add it to the history."""
    entries = [lu.new_entry(n, result, details) for n in names]

    def change(state):
        done = state.setdefault("videos", {}).setdefault(lu.server_key(server), {})
        for n in names:
            done[n] = {"sig": sig_of.get(n), "result": result}
        state["history"] = (state["history"] + entries)[-lu.HISTORY_SIZE:]
    lu.update_state(change)
    return entries


def upload_videos(server, key, names, mode, margin, cancel=None, report=print, add_entry=None, folder=VIDEO_DIR,
                  logs_folder=lu.LOGS_DIR, windows=None):
    """Upload the segments with these names, per flight or full (mode "flights" or "full").
    windows: only the clips of these flights [(takeoff, landing)] (from the Flights view), the segments are then
    not marked uploaded (they may have other flights). Returns "Uploaded" when every clip was uploaded, "Waiting"
    when a flight is not on the server yet, else None."""
    def add(entries):
        for e in entries:
            if add_entry:
                add_entry(e)

    videos = scan_videos(folder)
    selected = [v for v in videos if v["name"] in names]
    busy = [v["name"] for v in selected if v["recording"]]
    selected = [v for v in selected if not v["recording"]]
    if busy:
        add(lu.new_entry(n, "Skipped", "still being recorded") for n in busy)
    if not selected:
        report("Video upload: nothing to upload")
        return
    sig_of = {v["name"]: v["sig"] for v in videos}
    report("Video upload: finding the flights...")
    clips = [c for c in plan(selected, videos, mode, margin, logs_folder, windows) if overlaps(c, windows)]
    no_flight = [v["name"] for v in selected if not any(v["name"] in c["sources"] for c in clips)]
    if no_flight and windows is None:
        add(record(server, no_flight, sig_of, "No flight", "no flight in the logs of that time (Upload full to upload it)"))
    if not clips:
        report("Video upload: no flight in the selected videos")
        return None
    client = lu.Client(server, key)
    try:
        targets, categories = match(client, clips)
    except (OSError, lu.http.client.HTTPException, RuntimeError) as e:
        report(f"Video upload: stopped, {e}")
        add([lu.new_entry("", "Failed", f"video flight match: {e}")])
        return None
    category = CATEGORY if CATEGORY in categories else None
    results = {}    # segment name: [(ok, text)]
    with tempfile.TemporaryDirectory(prefix="pprz_video_") as tmp:
        for i, (clip, found) in enumerate(zip(clips, targets)):
            if cancel is not None and cancel.is_set():
                report("Video upload: stopped")
                break
            if not found:
                for n in clip["sources"]:
                    if n in names:
                        results.setdefault(n, []).append((None, f"{clip['name']}: flight not on the server yet"))
                continue
            try:
                report(f"Video upload: cutting {i + 1}/{len(clips)}...")
                path = make_clip(clip, tmp)
                report(f"Video upload: uploading {i + 1}/{len(clips)} ({lu.human_size(os.path.getsize(path))})...")
                what = "full recording" if mode == "full" else f"flight with {margin:g} s before and after"
                description = (f"{clip['label']} camera, {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(clip['start']))}"
                               f", {clip['end'] - clip['start']:.0f} s ({what}), recorded by PprzGCS")
                res = upload_attachment(client, path, clip["name"], description, found, category)
                flights = ", ".join(t["label"] or f"flight {t['id']}" for t in found)
                text = f"{clip['name']} → {flights}" + (" (already there)" if res.get("duplicate") else "")
                ok = True
                os.remove(path)
            except (OSError, lu.http.client.HTTPException, RuntimeError) as e:
                ok, text = False, f"{clip['name']}: {e}"
            for n in clip["sources"]:
                if n in names:      # not a neighbour segment which has other flights
                    results.setdefault(n, []).append((ok, text))
    uploaded = 0
    for n, outcome in results.items():
        details = "; ".join(t for _, t in outcome)
        if all(ok for ok, _ in outcome):
            uploaded += 1
            add(record(server, [n], sig_of, "Uploaded", details) if windows is None else
                [lu.new_entry(n, "Uploaded", details)])
        elif any(ok is False for ok, _ in outcome):
            add([lu.new_entry(n, "Failed", details)])     # not remembered: tried again on the next upload
        else:
            add([lu.new_entry(n, "Waiting", details + " (upload the log, then try again)")])
    report(f"Video upload: {uploaded}/{len(selected)} videos uploaded")
    outcomes = [ok for outcome in results.values() for ok, _ in outcome]
    if outcomes and all(outcomes) and len(results) == len({n for c in clips for n in c["sources"] if n in names}):
        return "Uploaded"
    return "Waiting" if outcomes and None in outcomes and False not in outcomes else None
