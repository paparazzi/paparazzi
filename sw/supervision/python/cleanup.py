# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Delete local logs, videos and audio from the log upload tab, and clean up what is on the log server.

The files are found like the log upload does: the .data/.log pairs below the logs folder (with a .tlm of the
same name), the PprzGCS videos and the audio with its transcripts. Each item knows whether it is on the server:
- a log: uploaded or already on the server (log upload state, unchanged since)
- a video segment: uploaded itself, or every flight it has (with the margin) has its video uploaded from this
  segment (a segment found after that upload is not); an empty segment (no frames) is junk and counts as safe
- an audio file: the audio itself uploaded (not only the transcript), per file or for every flight it has (from
  this file)
Deleting is permanent (the logs folder is often on a shared or slow disk where a trash copies everything).
"""
import os
import time

import audio_upload as au
import flight_media as fm
import log_upload as lu
import video_upload as vu

ON_SERVER = ("Uploaded", "On server")
NO_FLIGHT = ("No flight", "Simulation", "Skipped")    # log upload results of logs without a flight, or empty


def item(kind, name, paths, uploaded, why, flights=0):
    sizes, mtimes = [], []
    for p in paths:
        try:
            st = os.stat(p)
            sizes.append(st.st_size)
            mtimes.append(st.st_mtime)
        except OSError:
            pass
    # mtime: of the main file (the first), not of e.g. its transcript
    return {"kind": kind, "name": name, "paths": [p for p in paths if os.path.exists(p)], "size": sum(sizes),
            "mtime": mtimes[0] if mtimes else 0, "uploaded": uploaded, "why": why, "flights": flights}


def collect(server, margin=vu.DEFAULT_MARGIN, cancel=None):
    """Every log, video and audio item, with its upload state."""
    with lu.STATE_LOCK:
        state = lu.load_state()
    sk = lu.server_key(server)
    logs = state["servers"].get(sk, {})
    videos_done = state.get("videos", {}).get(sk, {})
    audio_done = state.get("audio", {}).get(sk, {})
    flights = fm.status(server, fm.scan_flights(None, cancel=cancel), margin)
    items = []
    remember = []   # media on the server through their flights: kept per file, still known once the log is deleted
    # media with a flight in the logs: still known once that log is deleted, so they never become "no flight"
    had_flight = state.get("media_flight", {})
    seen = {"videos": set(), "audio": set()}
    flown = {"videos": set(), "audio": set()}

    def no_flight_why(kind, name):
        return "its flight log was deleted, not uploaded" if name in had_flight.get(kind, {}) else "no flight in the logs"
    for name, data, log, ds, ls in lu.find_pairs(lu.LOGS_DIR):
        entry = logs.get(name) or {}
        ok = entry.get("result") in ON_SERVER and entry.get("sig") == lu.signature(ds, ls)
        same = entry.get("sig") == lu.signature(ds, ls)
        why = "on the server" if ok else (entry.get("result", "not uploaded") if same else "not uploaded").lower()
        paths = [data, log] + [p for p in (data[:-5] + ".tlm",) if os.path.exists(p)]
        items.append(item("Log", name, paths, ok, why))
        # skipped on purpose, not on the server (Clean up deletes them only when asked)
        items[-1]["no_flight"] = same and entry.get("result") in NO_FLIGHT

    def per_flight(x, key):
        mine = [f for f in flights if any(y["name"] == x["name"] for y in f[key])]
        return mine

    for v in vu.scan_videos():
        seen["videos"].add(v["name"])
        if v["recording"]:
            continue
        mine = per_flight(v, "videos")
        if mine:
            flown["videos"].add(v["name"])
        entry = videos_done.get(v["name"]) or {}
        if v["end"] - v["start"] < 1:
            ok, why = True, "empty (no video)"
        elif entry.get("result") == "Uploaded" and entry.get("sig") == v["sig"]:
            ok, why = True, "on the server"
        elif mine and all(v["name"] in f["video_covered"] for f in mine):
            ok, why = True, f"its flight{'s' if len(mine) > 1 else ''} on the server"
            remember.append(("videos", v["name"], {"sig": v["sig"], "result": "Uploaded"}))
        else:
            ok, why = False, no_flight_why("videos", v["name"]) if not mine else "not uploaded"
        items.append(item("Video", v["name"], [v["path"]], ok, why, len(mine)))
        # recorded without a flight (e.g. on the ground)
        items[-1]["no_flight"] = not ok and not mine and v["name"] not in had_flight.get("videos", {})
    for a in au.scan_audio():
        seen["audio"].add(a["name"])
        if a["recording"]:
            continue
        mine = per_flight(a, "audio")
        if mine:
            flown["audio"].add(a["name"])
        entry = audio_done.get(a["name"]) or {}
        base = os.path.splitext(a["path"])[0]
        paths = [a["path"], base + au.TRANSCRIPT_EXT, base + ".txt"]
        if entry.get("result") == "Uploaded" and entry.get("sig") == a["sig"] and entry.get("audio"):
            ok, why = True, "on the server"
        elif mine and all(a["name"] in f["audio_covered"] for f in mine):
            ok, why = True, f"its flight{'s' if len(mine) > 1 else ''} on the server"
            remember.append(("audio", a["name"], {"sig": a["sig"], "result": "Uploaded", "audio": True}))
        elif mine and all(f["transcript_done"] for f in mine):
            ok, why = False, "only the transcript is on the server"
        else:
            ok, why = False, no_flight_why("audio", a["name"]) if not mine else "not uploaded"
        items.append(item("Audio", a["name"], paths, ok, why, len(mine)))
        items[-1]["no_flight"] = not ok and not mine and a["name"] not in had_flight.get("audio", {})
    # the media files still there, which have (or had) a flight
    keep = {k: sorted((set(had_flight.get(k, {})) & seen[k]) | flown[k]) for k in seen}
    changed = any(set(keep[k]) != set(had_flight.get(k, {})) for k in seen)
    if remember or changed:
        def change(state):
            for kind, name, entry in remember:
                state.setdefault(kind, {}).setdefault(sk, {})[name] = entry
            if changed:
                state["media_flight"] = {k: {n: True for n in keep[k]} for k in keep}
        lu.update_state(change)
    return items, flights


def for_flights(items, flights):
    """The items of these flights: their log and the videos and audio around them."""
    names = {("Log", p["log"]) for f in flights for p in f["logs"]}
    names |= {("Video", v["name"]) for f in flights for v in f["videos"]}
    names |= {("Audio", a["name"]) for f in flights for a in f["audio"]}
    return [i for i in items if (i["kind"], i["name"]) in names]


def delete(items, server, report=print):
    """Delete the files of the items; returns the history entries."""
    entries = []
    for i in items:
        failed = []
        for p in i["paths"]:
            try:
                os.remove(p)
            except FileNotFoundError:
                pass
            except OSError as e:
                failed.append(f"{os.path.basename(p)}: {e.strerror}")
        details = f"{lu.human_size(i['size'])} deleted ({i['why']})" if not failed else "; ".join(failed)
        entries.append(lu.new_entry(i["name"], "Deleted" if not failed else "Failed", details))
    def change(state):
        state["history"] = (state["history"] + entries)[-lu.HISTORY_SIZE:]
    lu.update_state(change)
    report(f"Clean up: {sum(e[2] == 'Deleted' for e in entries)} deleted")
    return entries


def candidates(items, days, no_flight=False):
    """What Clean up deletes: on the server (or without a flight when asked: logs, videos, audio) and older
    than days."""
    return sorted((i for i in older_than(items, days) if i["uploaded"] or (no_flight and i.get("no_flight"))),
                  key=lambda i: (i["kind"], i["name"]))


def older_than(items, days):
    limit = time.time() - days * 86400
    return [i for i in items if i["mtime"] < limit]
