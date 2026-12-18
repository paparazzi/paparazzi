# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Words for the transcription of the PprzGCS audio, made automatically from the logs of the same time.

Whisper hears names it was told about much better ("hotwords" for faster-whisper, "prompt" for OpenAI), but it
takes only about 200 tokens, so the words are ranked and the list is cut:
1. what happened while recording: the flight plan blocks entered, the autopilot modes and the settings changed,
   from the .data logs of that time,
2. of the aircraft in those logs (from the .log): their names, airframe, flight plan, blocks and waypoints,
3. the words of the fixes learned from reviews and the extra words of the settings,
4. common words of flying with Paparazzi (BUILT_IN),
5. the names of the settings of those aircraft.
Names are written as they are spoken: drop_zone1 becomes "drop zone 1", Takeoff-Standby "Takeoff Standby".
The fixes learned from reviewed transcripts ("way point three" -> "WP3") are kept in VOCAB_FILE and applied to
the text after the transcription.
"""
import difflib
import json
import os
import re
import threading

import log_upload as lu

VOCAB_FILE = os.path.join(lu.utils.PAPARAZZI_HOME, "var", "transcription_vocabulary.json")
MAX_CHARS = 600         # about 150 tokens: faster-whisper keeps at most 223 tokens of hotwords
MAX_FIX_WORDS = 4       # longer edits in a review are corrections of what was said, not of a word
BUILT_IN = ("Paparazzi", "PprzGCS", "arm", "disarm", "takeoff", "landing", "transition", "hover", "forward flight",
            "waypoint", "flight plan", "block", "AUTO1", "AUTO2", "MANUAL", "NAV", "HOME", "KILL", "failsafe",
            "geofence", "RTL", "RC", "GPS fix", "RTK", "telemetry", "datalink", "link lost", "battery", "voltage",
            "throttle", "airspeed", "altitude", "heading", "wind", "kill switch", "safety pilot", "GCS", "angles",
            "yaw", "pitch", "roll", "tilt", "trim")
# Messages with the flight plan block and the autopilot mode, as in the logbook
BLOCK_FIELDS = (("ROTORCRAFT_NAV_STATUS", "cur_block"), ("NAVIGATION", "cur_block"))
MODE_FIELDS = (("ROTORCRAFT_STATUS", "ap_mode"), ("PPRZ_MODE", "ap_mode"), ("STATE_MACHINE", "ap_mode"))
_lock = threading.Lock()


# --- names as they are spoken

def spoken(name):
    """A name as it is said: separators as spaces, camelCase and the number of a word apart (zone1); acronyms and
    short names with a number (AUTO2, WP3, p1) are kept. None for names which are no words (numbers, single letters)."""
    name = name.rsplit(".", 1)[-1] if re.match(r"^[A-Za-z]\w*\.\w", name) else name   # group.block: the block
    name = re.sub(r"[_\-./:]+", " ", name)
    name = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", name)            # camelCase
    name = re.sub(r"(?<=[a-z]{3})(?=\d)", " ", name)            # zone1, not p1
    name = " ".join(name.split())
    name = re.sub(r"(?<=\w) (mm|cm|m|deg|rad|s|ms|hz|Hz|pct|pprz|us)$", "", name)     # a unit is not said
    if len(re.sub(r"[^A-Za-z]", "", name)) < 2:
        return None
    return name


def _unique(words):
    seen, out = set(), []
    for w in words:
        if w and w.lower() not in seen:
            seen.add(w.lower())
            out.append(w)
    return out


# --- the .log: the configuration of the aircraft

def _attr(tag, name):
    m = re.search(r'\b' + name + r'="([^"]*)"', tag, re.I)
    return m.group(1) if m else None


def log_info(log):
    """{"start": unix time of the log, "aircraft": {ac_id: {...}}, "fields": {...}, "values": {...}} from the .log:
    per aircraft its name, airframe, flight plan, blocks and waypoints (in order) and settings (in the order of
    their index); fields: {message: {field: token index in a .data line}}, values: {message: {field: [names]}}
    for the messages of BLOCK_FIELDS and MODE_FIELDS and SETTING."""
    with open(log, encoding="utf-8", errors="replace") as f:
        text = f.read()
    m = re.search(r'<configuration\b[^>]*\btime_of_day="([\d.]+)"', text)
    info = {"start": float(m.group(1)) if m else None, "aircraft": {}, "fields": {}, "values": {}}
    conf_end = text.find("</conf>")
    conf = text[:conf_end] if conf_end > 0 else text
    tags = list(re.finditer(r"<aircraft\b[^>]*>", conf))
    for i, tag in enumerate(tags):
        ac_id = _attr(tag.group(0), "ac_id")
        if ac_id is None:
            continue
        section = conf[tag.end():tags[i + 1].start() if i + 1 < len(tags) else len(conf)]
        airframe = re.search(r"<airframe\b[^>]*>", section)
        fp = re.search(r"<flight_plan\b[^>]*>", section)
        fp_end = section.find("</flight_plan>")
        plan = section[fp.start():fp_end] if fp and fp_end > 0 else ""
        settings = section[section.find("<dl_settings"):] if "<dl_settings" in section else ""
        info["aircraft"][int(ac_id)] = {
            "name": _attr(tag.group(0), "name"),
            "airframe": _attr(airframe.group(0), "name") if airframe else None,
            "flight_plan": _attr(fp.group(0), "name") if fp else None,
            "blocks": [_attr(b, "name") for b in re.findall(r"<block\b[^>]*>", plan, re.I)],
            "waypoints": [_attr(w, "name") for w in re.findall(r"<waypoint\b[^>]*>", plan, re.I)],
            "settings": [_attr(s, "shortname") or (_attr(s, "var") or "").rsplit(".", 1)[-1]
                         for s in re.findall(r"<dl_setting\b[^>]*>", settings, re.I)]}
    wanted = {msg for msg, _ in BLOCK_FIELDS + MODE_FIELDS} | {"SETTING"}
    for cls in re.finditer(r'<msg_class\b[^>]*\bname="(telemetry|datalink)"[^>]*>(.*?)</msg_class>', text, re.I | re.S):
        for msg in re.finditer(r'<message\b[^>]*\bname="([^"]+)"[^>]*>(.*?)</message>', cls.group(2), re.I | re.S):
            if msg.group(1) not in wanted or msg.group(1) in info["fields"]:
                continue
            fields = re.findall(r"<field\b[^>]*>", msg.group(2), re.I)
            names = [_attr(f, "name") for f in fields]
            info["fields"][msg.group(1)] = {n: 3 + i for i, n in enumerate(names)}   # after time, sender, name
            info["values"][msg.group(1)] = {n: (_attr(f, "values") or "").split("|")
                                            for n, f in zip(names, fields) if _attr(f, "values")}
    return info


# --- the .data: what happened

def data_events(data, info, start, end):
    """{"aircraft": {ac_id: lines}, "blocks": {(ac_id, index): count}, "modes": {name: count},
    "settings": {(ac_id, index): count}} of the .data lines between start and end (unix time)."""
    t0 = info["start"]
    out = {"aircraft": {}, "blocks": {}, "modes": {}, "settings": {}}
    if t0 is None:
        return out
    block_at = {m.encode(): info["fields"].get(m, {}).get(f) for m, f in BLOCK_FIELDS}
    mode_at = {m.encode(): (info["fields"].get(m, {}).get(f), info["values"].get(m, {}).get(f, []))
               for m, f in MODE_FIELDS}
    setting = info["fields"].get("SETTING", {})
    setting_index, setting_ac = setting.get("index", 3), setting.get("ac_id", 4)
    last_block, last_mode = {}, {}
    with open(data, "rb") as f:
        for line in f:
            parts = line.split()
            if len(parts) < 3:
                continue
            try:
                t = t0 + float(parts[0])
            except ValueError:
                continue
            if t < start:
                continue
            if t > end:
                break
            msg = parts[2]
            try:
                ac = int(parts[1])
                if msg == b"SETTING":
                    key = (int(parts[setting_ac]), int(parts[setting_index]))
                    out["settings"][key] = out["settings"].get(key, 0) + 1
                    continue
                out["aircraft"][ac] = out["aircraft"].get(ac, 0) + 1
                if block_at.get(msg) is not None:
                    b = int(parts[block_at[msg]])
                    if last_block.get(ac) != b:      # count the times a block is entered
                        last_block[ac] = b
                        out["blocks"][(ac, b)] = out["blocks"].get((ac, b), 0) + 1
                elif msg in mode_at and mode_at[msg][0] is not None:
                    i, names = mode_at[msg]
                    value = parts[i].decode(errors="replace")
                    name = names[int(value)] if value.isdigit() and int(value) < len(names) else value
                    if last_mode.get(ac) != name:
                        last_mode[ac] = name
                        out["modes"][name] = out["modes"].get(name, 0) + 1
            except (ValueError, IndexError):
                continue
    return out


def log_words(start, end, folder=lu.LOGS_DIR):
    """(used, known, settings): the words of what happened between start and end, of the aircraft flying then, and
    the names of their settings, from the logs of folder."""
    import video_upload as vu
    used, known, setting_names = [], [], []
    for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else ():
        m = vu.LOG_RE.match(f)
        if not m:
            continue
        data = os.path.join(folder, f)
        log = data[:-5] + ".log"
        try:
            if os.stat(data).st_mtime < start or vu.parse_time(m.group(1)) > end or not os.path.exists(log):
                continue
            info = log_info(log)
            events = data_events(data, info, start, end)
        except (OSError, ValueError):
            continue
        aircraft = {ac: info["aircraft"][ac] for ac in events["aircraft"] if ac in info["aircraft"]}
        rank = lambda counts: [k for k, _ in sorted(counts.items(), key=lambda kv: -kv[1])]
        for ac, b in rank(events["blocks"]):
            blocks = aircraft.get(ac, {}).get("blocks", [])
            if b < len(blocks):
                used.append(blocks[b])
        used += [m for m in rank(events["modes"]) if not m.isdigit()]
        for ac, i in rank(events["settings"]):
            names = info["aircraft"].get(ac, {}).get("settings", [])
            if i < len(names):
                used.append(names[i])
        for a in aircraft.values():
            known += [a["name"], a["airframe"], a["flight_plan"]] + a["blocks"] + a["waypoints"]
            setting_names += a["settings"]
    return used, known, setting_names


# --- the hints

def hints(start, end, extra="", folder=lu.LOGS_DIR):
    """The words for the transcription of the audio between start and end, most likely first, as one string of at
    most MAX_CHARS, and the number of words in it."""
    used, known, setting_names = log_words(start, end, folder)
    fixes = load_fixes()
    words = [spoken(w) for w in used + known if w]
    words += list(fixes.values()) + [w.strip() for w in re.split(r"[,;\n]", extra or "")]
    words += list(BUILT_IN) + [spoken(w) for w in setting_names if w]
    out, size = [], 0
    for w in _unique(w for w in words if w):
        if size + len(w) + 2 > MAX_CHARS:
            break
        out.append(w)
        size += len(w) + 2
    return ", ".join(out), len(out)


def is_hint_echo(text, hint_text):
    """True for a segment which only repeats the hints (Whisper does this on noise): three or more of them in a
    row, separated by commas."""
    if not hint_text:
        return False
    known = {w.lower() for w in hint_text.split(", ")}
    items = [w.strip(" .").lower() for w in text.split(",")]
    return len(items) >= 3 and sum(w in known for w in items) >= len(items) - 1


# --- fixes learned from reviewed transcripts

def load_fixes():
    """{heard (lower case): meant}"""
    try:
        with open(VOCAB_FILE) as f:
            return {k.lower(): v for k, v in json.load(f).get("fixes", {}).items()}
    except (OSError, ValueError, AttributeError):
        return {}


def save_fixes(new):
    """Add the fixes {heard: meant}."""
    with _lock:
        try:
            with open(VOCAB_FILE) as f:
                state = json.load(f)
        except (OSError, ValueError):
            state = {}
        fixes = state.setdefault("fixes", {})
        for heard, meant in new.items():
            fixes[heard.lower()] = meant
        os.makedirs(os.path.dirname(VOCAB_FILE), exist_ok=True)
        with open(VOCAB_FILE + ".tmp", "w") as f:
            json.dump(state, f, indent=1, ensure_ascii=False)
        os.replace(VOCAB_FILE + ".tmp", VOCAB_FILE)


def apply_fixes(text, fixes=None):
    """The text with the learned fixes applied (whole words, case ignored, longest first)."""
    fixes = load_fixes() if fixes is None else fixes
    for heard in sorted(fixes, key=len, reverse=True):
        text = re.sub(r"(?<!\w)" + re.escape(heard) + r"(?!\w)", lambda _: fixes[heard], text, flags=re.I)
    return text


def learn(heard, meant):
    """The word fixes in an edit of a line: [(heard, meant)], each at most MAX_FIX_WORDS words on either side."""
    a, b = heard.split(), meant.split()
    strip = lambda ws: " ".join(ws).strip(".,!?;:")
    out = []
    for op, i1, i2, j1, j2 in difflib.SequenceMatcher(a=[w.lower().strip(".,!?;:") for w in a],
                                                       b=[w.lower().strip(".,!?;:") for w in b]).get_opcodes():
        if op == "equal":       # only the case changed (auto2 -> AUTO2), word by word
            pairs = [(strip([x]), strip([y])) for x, y in zip(a[i1:i2], b[j1:j2])]
        elif op == "replace" and i2 - i1 <= MAX_FIX_WORDS and j2 - j1 <= MAX_FIX_WORDS:
            pairs = [(strip(a[i1:i2]), strip(b[j1:j2]))]
        else:
            continue
        for x, y in pairs:
            if not x or not y or x == y or not re.search(r"[A-Za-z]", y):
                continue
            if x.lower() == y.lower() and x[1:] == y[1:]:
                continue        # a capital at the start of a sentence
            out.append((x, y))
    return out
