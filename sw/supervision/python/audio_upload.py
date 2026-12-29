# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Transcribe the audio PprzGCS records (var/logs/audio) and upload the transcripts to the log server.

PprzGCS writes a file per microphone, a new one every few minutes, named <yy_mm_dd__HH_MM_SS>__audio__<labels>.opus
(local time), with "start_unix_time=<t> ... channels=<label;label>" in its comment: one label per channel
(e.g. a DJI Mic receiver, one pilot per channel). A file with a label per channel is transcribed per channel, the
label as the speaker; a speech segment heard louder on another channel (crosstalk) is dropped. Otherwise, or
when the channels are the same (a receiver in mono or merged mode), the channels are mixed and the labels are the
speaker.
The transcription runs locally with faster-whisper (offline, the model is downloaded once) or with the OpenAI
API (audio/transcriptions, the audio is sent to OpenAI), chosen in the Settings of the log upload. It is kept next to the audio
file (<name>.transcript.json, and <name>.txt to read), so it runs only once per file. What is uploaded is a JSON
transcript the log server shows on the flight page (transcript_json), with only the lines kept in the review. The names of the flight
plans, modes and settings in the logs of that time are given to it as hints, and the fixes learned from reviewed
transcripts are applied to the text (vocabulary.py).
"Per flight" finds the flights like the videos (video_upload.py) and uploads one transcript per flight with the
margin before and after, of every microphone, linked to the flight(s) the server finds for its time; "Full"
uploads the transcript of each selected file. With "With audio" the audio is uploaded as well, cut the same way.
What was uploaded is remembered per server in the log upload state file, "audio": {file name: result}.
The transcript of a flight can be reviewed and edited before the upload (transcript_dialog.py): the edited lines
are kept in var/logs/audio/edited/<flight>.json and used instead of the transcription for that flight.
"""
import hashlib
import http.client
import json
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
import uuid

import numpy as np

import log_upload as lu
import video_upload as vu
import vocabulary

AUDIO_DIR = os.path.join(lu.LOGS_DIR, "audio")
NAME_RE = re.compile(r"^(\d\d_\d\d_\d\d__\d\d_\d\d_\d\d)__audio__(.+)\.(opus|flac|ogg|wav)$")
TRANSCRIPT_EXT = ".transcript.json"
RATE = 16000                # Hz, what Whisper works with
CROSSTALK_DB = 6            # a segment heard this much louder on another channel is that channel's
SAME_DB = 30                # channels which differ this much less than they are loud are the same (mixed)
SILENCE_DB = -60            # dBFS, quieter segments are hallucinations on silence
PAUSE = 0.8                 # s between two words which starts a new line
SENTENCE_PAUSE = 0.3        # s after the end of a sentence which starts a new line
LONG_LINE = 10              # s, a longer line is transcribed again with word timestamps to split it at its pauses
KEPT_WORDS = 0.9            # the split is used only when it has this part of the words of the line
NO_SPEECH = 0.6             # OpenAI segments more likely no speech than this are dropped
OPENAI_HOST = "api.openai.com"
OPENAI_MODEL = "whisper-1"  # the model which gives timestamps per segment
OPENAI_MAX_BYTES = 25 * 2**20
CATEGORIES = ("Transcript", "Audio", "Media")
LOCAL_MODELS = ("tiny", "base", "small", "medium", "large-v3", "turbo")


def probe(path):
    """(duration, channels, comment) from ffprobe; duration None when unknown."""
    try:
        out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "a:0", "-show_entries",
                              "format=duration:stream=channels:stream_tags:format_tags", "-of", "json", path],
                             capture_output=True, text=True, timeout=30).stdout
        info = json.loads(out or "{}")
        stream = (info.get("streams") or [{}])[0]
        tags = {k.lower(): v for k, v in {**info.get("format", {}).get("tags", {}), **stream.get("tags", {})}.items()}
        return float(info["format"]["duration"]), int(stream.get("channels", 1)), tags.get("comment", "")
    except (OSError, ValueError, TypeError, KeyError, subprocess.TimeoutExpired):
        return None, 1, ""


_probe_cache = {}


def transcript_path(path):
    return os.path.splitext(path)[0] + TRANSCRIPT_EXT


def load_transcript(audio):
    """The stored transcript of an audio dict when it is of the file as it is now, else None."""
    try:
        with open(transcript_path(audio["path"])) as f:
            t = json.load(f)
    except (OSError, ValueError):
        return None
    return t if t.get("sig") == audio["sig"] else None


def scan_audio(folder=None):
    """The audio files as dicts: name, path, label, speakers, channels, start, end, size, sig, recording, transcript
    (the stored transcript dict or None)."""
    folder = folder or AUDIO_DIR
    files = []
    now = time.time()
    for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else ():
        m = NAME_RE.match(f)
        if not m:
            continue
        path = os.path.join(folder, f)
        try:
            st = os.stat(path)
            start = vu.parse_time(m.group(1))
        except (OSError, ValueError):
            continue
        recording = now - st.st_mtime < vu.RECORDING_QUIET
        key = (path, st.st_size, st.st_mtime_ns)
        if key not in _probe_cache and not recording:
            _probe_cache[key] = probe(path)
        duration, channels, comment = _probe_cache.get(key, (None, 1, ""))
        t0 = re.search(r"start_unix_time=([\d.]+)", comment)
        if t0:
            start = float(t0.group(1))      # to the millisecond, the name only to the second
        labels = re.search(r"channels=(.*)$", comment)
        speakers = [s.strip() for s in labels.group(1).split(";")] if labels else \
            [s.replace("_", " ") for s in m.group(2).split("+")]
        if duration is None:
            duration = max(st.st_mtime - start, 0)
        a = {"name": f, "path": path, "label": m.group(2), "speakers": [s for s in speakers if s] or [m.group(2)],
             "channels": channels, "start": start, "end": start + duration, "size": st.st_size,
             "recording": recording, "sig": [st.st_size, st.st_mtime_ns]}
        a["transcript"] = None if recording else load_transcript(a)
        files.append(a)
    return files


# --- transcription

def decode(path, channels):
    """The audio as float32 samples at RATE, shape (n, channels)."""
    r = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-i", path, "-map", "0:a:0",
                        "-ac", str(channels), "-ar", str(RATE), "-f", "f32le", "-"], capture_output=True)
    if r.returncode != 0:
        raise RuntimeError(f"ffmpeg: {(r.stderr.decode(errors='replace') or 'failed').strip().splitlines()[-1]}")
    return np.frombuffer(r.stdout, dtype=np.float32).reshape(-1, channels)


def level_db(samples):
    if len(samples) == 0:
        return -120.0
    return 10 * np.log10(float(np.mean(np.square(samples, dtype=np.float64))) + 1e-12)


def same_channels(samples):
    """True when every channel is the same as the first (a receiver in mono or merged mode): a channel per
    speaker would give each line once per channel."""
    first = samples[:, 0]
    return all(level_db(samples[:, c] - first) < level_db(first) - SAME_DB for c in range(1, samples.shape[1]))


_models = {}
_model_lock = threading.Lock()
WHISPER_PACKAGE = "faster-whisper"


def whisper_version():
    """The installed faster-whisper version, None when it is not installed (for the Python running this Center)."""
    import importlib.metadata
    try:
        return importlib.metadata.version(WHISPER_PACKAGE)
    except importlib.metadata.PackageNotFoundError:
        return None


def whisper_install_command():
    """pip for the Python running this Center (not another pip3 in the PATH), for the user only."""
    return [sys.executable, "-m", "pip", "install", "--user", "--upgrade", WHISPER_PACKAGE]


def whisper_install_problem(output):
    """What to do when the install failed, from the pip output."""
    command = " ".join(whisper_install_command())
    if "No module named pip" in output:
        return "pip is not installed for this Python: install it (Ubuntu: sudo apt install python3-pip) and try again."
    if "externally-managed-environment" in output:
        # not --break-system-packages: its packages (numpy, ...) in ~/.local can break the system's Python tools
        return ("This Python is managed by the system (Ubuntu 23.04 and later), pip does not install in it. Run "
                "Paparazzi in its virtual environment (./install.sh --venv, then source pprzEnv/bin/activate "
                "before ./paparazzi) and install again, or use the OpenAI engine.")
    if "No matching distribution" in output or "Could not find a version" in output:
        return (f"No faster-whisper for Python {sys.version.split()[0]} on this system (it needs 64-bit Python "
                "3.9 or later); use the OpenAI engine instead.")
    if "Could not fetch URL" in output or "Failed to establish a new connection" in output:
        return "No internet connection to the Python package index: connect and try again."
    if "No space left" in output:
        return "No space left on the disk."
    return f"Run in a terminal to see why:\n{command}"


def add_user_site():
    """Make a package installed with --user importable without restarting: the user site folder is only in
    sys.path when it existed at start-up."""
    import importlib
    import site
    path = site.getusersitepackages()
    if os.path.isdir(path) and path not in sys.path:
        site.addsitedir(path)
    importlib.invalidate_caches()


def local_model(name, report):
    with _model_lock:
        if name not in _models:
            try:
                from faster_whisper import WhisperModel
            except ImportError:
                raise RuntimeError("faster-whisper is not installed: install it in the Settings of the log upload, "
                                   "or use the OpenAI engine")
            report(f"Transcription: loading the {name} model (downloaded the first time)...")
            _models[name] = WhisperModel(name, device="cpu", compute_type="int8")
        return _models[name]


def transcribe_local(samples, settings, cancel, report, progress):
    """[(start, end, text)] in seconds from the start of the mono samples, with faster-whisper."""
    model = local_model(settings.get("model") or "turbo", report)
    language = settings.get("language") or None
    options = dict(language=language, multilingual=language is None, vad_filter=True, beam_size=5,
                   condition_on_previous_text=False, hotwords=settings.get("hints") or None)
    # (not with word_timestamps: they move where the next window starts, and lines are lost)
    segments, _ = model.transcribe(samples, **options)
    result = []
    for s in segments:      # a generator: transcribed while iterated
        if cancel is not None and cancel.is_set():
            raise InterruptedError
        text = s.text.strip()
        lines = [(s.start, s.end, text)]
        if s.end - s.start > LONG_LINE:     # several call-outs in one line (turbo above all): split at the pauses
            a, b = int(s.start * RATE), int(s.end * RATE)
            words = [w for p in model.transcribe(samples[a:b], word_timestamps=True, **options)[0] for w in p.words]
            split = split_at_pauses(words, s.start)
            if len(" ".join(t for _, _, t in split).split()) >= KEPT_WORDS * len(text.split()):
                lines = split
        result += lines
        progress(s.end)
    return result


def split_at_pauses(words, offset=0.0):
    """[(start, end, text)] of the words (times from offset), a line per pause: a new line after PAUSE without
    speech, or SENTENCE_PAUSE after a sentence."""
    lines, current = [], []
    for w in words:
        if current:
            gap = w.start - current[-1].end
            if gap >= PAUSE or (gap >= SENTENCE_PAUSE and current[-1].word.strip().endswith((".", "?", "!"))):
                lines.append(current)
                current = []
        current.append(w)
    if current:
        lines.append(current)
    return [(offset + ws[0].start, offset + ws[-1].end, "".join(w.word for w in ws).strip()) for ws in lines]


def transcribe_openai(samples, settings, cancel, report, progress):
    """[(start, end, text)] in seconds from the start of the mono samples, with the OpenAI API."""
    key = lu.resolve_key(settings.get("openai_key", "")) if settings.get("openai_key") else ""
    if not key:
        raise RuntimeError("no OpenAI API key")
    with tempfile.TemporaryDirectory(prefix="pprz_audio_") as tmp:
        ogg = os.path.join(tmp, "audio.ogg")
        r = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-f", "f32le", "-ar", str(RATE),
                            "-ac", "1", "-i", "-", "-c:a", "libopus", "-b:a", "24k", ogg],
                           input=samples.astype(np.float32).tobytes(), capture_output=True)
        if r.returncode != 0:
            raise RuntimeError("ffmpeg: cannot encode the audio for OpenAI")
        with open(ogg, "rb") as f:
            audio = f.read()
    if len(audio) > OPENAI_MAX_BYTES:
        raise RuntimeError("audio file too large for the OpenAI API")
    boundary = uuid.uuid4().hex
    fields = {"model": OPENAI_MODEL, "response_format": "verbose_json", "timestamp_granularities[]": "segment"}
    if settings.get("language"):
        fields["language"] = settings["language"]
    if settings.get("hints"):
        fields["prompt"] = settings["hints"]
    body = b"".join(f'--{boundary}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode()
                    for k, v in fields.items())
    body += (f'--{boundary}\r\nContent-Disposition: form-data; name="file"; filename="audio.ogg"\r\n'
             f'Content-Type: audio/ogg\r\n\r\n').encode() + audio + f"\r\n--{boundary}--\r\n".encode()
    client = lu.Client("https://" + OPENAI_HOST, key)      # through the proxy (https_proxy), as the log upload
    try:
        data = client.request("POST", "/v1/audio/transcriptions", body,
                              {"Content-Type": f"multipart/form-data; boundary={boundary}"})
    except lu.HTTPError as e:
        message = e.detail.get("message") if isinstance(e.detail, dict) else e.detail
        raise RuntimeError(f"OpenAI: {message or e.status}") from None
    progress(len(samples) / RATE)
    return [(s["start"], s["end"], s["text"].strip()) for s in data.get("segments") or []
            if s.get("no_speech_prob", 0) < NO_SPEECH]


def engine_name(settings):
    if settings.get("engine") == "openai":
        return f"OpenAI {OPENAI_MODEL}"
    return f"faster-whisper {settings.get('model') or 'turbo'}"


def transcribe_file(audio, settings, cancel=None, report=print):
    """Transcribe one audio dict (from scan_audio), store and return the transcript dict."""
    engine = transcribe_openai if settings.get("engine") == "openai" else transcribe_local
    try:
        hint_text, count = vocabulary.hints(audio["start"], audio["end"], settings.get("words", ""))
        report(f"Transcription: {audio['name']}, {count} words from the logs as hints")
    except (OSError, ValueError, RuntimeError) as e:
        hint_text = ""
        report(f"Transcription: no words from the logs, {e}")
    settings = dict(settings, hints=hint_text)
    fixes = vocabulary.load_fixes()
    samples = decode(audio["path"], audio["channels"])
    per_channel = audio["channels"] > 1 and len(audio["speakers"]) == audio["channels"]
    if per_channel and same_channels(samples):
        report(f"Transcription: {audio['name']}, the channels are the same (receiver in mono?): mixed")
        per_channel = False
    tracks = [(audio["speakers"][c], c) for c in range(audio["channels"])] if per_channel else \
        [(", ".join(audio["speakers"]), None)]
    length = len(samples) / RATE
    segments = []
    for i, (speaker, channel) in enumerate(tracks):
        mono = samples[:, channel] if channel is not None else samples.mean(axis=1)
        mono = np.ascontiguousarray(mono, dtype=np.float32)

        def progress(t):
            done = (i + min(t, length) / max(length, 1e-3)) / len(tracks)
            report(f"Transcription: {audio['name']} {done:.0%}")
        progress(0)
        for start, end, text in engine(mono, settings, cancel, report, progress):
            a, b = int(start * RATE), max(int(end * RATE), int(start * RATE) + 1)
            own = level_db(mono[a:b])
            if not text or own < SILENCE_DB or vocabulary.is_hint_echo(text, hint_text):
                continue
            text = vocabulary.apply_fixes(text, fixes)
            if channel is not None and any(level_db(samples[a:b, c]) > own + CROSSTALK_DB
                                           for c in range(audio["channels"]) if c != channel):
                continue    # the other pilot, heard on this microphone
            segments.append({"start": audio["start"] + start, "end": audio["start"] + end,
                             "speaker": speaker, "text": text})
    segments.sort(key=lambda s: s["start"])
    t = {"sig": audio["sig"], "engine": engine_name(settings), "language": settings.get("language") or "auto",
         "hints": hint_text, "start": audio["start"], "end": audio["end"], "speakers": [s for s, _ in tracks], "segments": segments}
    path = transcript_path(audio["path"])
    with open(path + ".tmp", "w") as f:
        json.dump(t, f, indent=1, ensure_ascii=False)
    os.replace(path + ".tmp", path)
    with open(os.path.splitext(audio["path"])[0] + ".txt", "w") as f:
        f.write(format_transcript(segments, audio["start"], audio["end"], t["speakers"], t["engine"],
                                  title=f"Transcript of {audio['name']}"))
    audio["transcript"] = t
    return t


def transcribe_files(files, settings, cancel=None, report=print, again=False):
    """Transcribe the audio dicts which have no transcript yet (again: all, the transcript is replaced only once
    the new one is done); returns {name: error} of the failed ones."""
    errors = {}
    todo = [a for a in files if (again or a["transcript"] is None) and not a["recording"]]
    for n, a in enumerate(todo):
        if cancel is not None and cancel.is_set():
            errors[a["name"]] = "stopped"
            continue
        try:
            report(f"Transcription: {n + 1}/{len(todo)} {a['name']}...")
            transcribe_file(a, settings, cancel, report)
        except InterruptedError:
            errors[a["name"]] = "stopped"
        except (OSError, RuntimeError, http.client.HTTPException, ValueError) as e:
            errors[a["name"]] = str(e)
    return errors


# --- per flight

def clock(t):
    return time.strftime("%H:%M:%S", time.localtime(t))


def format_transcript(segments, start, end, speakers, engine, title, flights=()):
    lines = [f"{title}, {time.strftime('%Y-%m-%d', time.localtime(start))} {clock(start)} - {clock(end)} (local time)"]
    takeoff = flights[0][0] if flights else None
    for a, b in flights:
        lines.append(f"Takeoff {clock(a)}, landing {clock(b)} ({b - a:.0f} s)")
    lines.append(f"Speakers: {', '.join(dict.fromkeys(speakers))}")
    lines.append(f"Transcribed automatically with {engine}: check the audio when it matters.")
    lines.append("")
    for s in segments:
        rel = ""
        if takeoff is not None:
            d = s["start"] - takeoff
            m, sec = divmod(int(abs(d)), 60)
            rel = f"T{'-' if d < 0 else '+'}{m:02d}:{sec:02d}  "
        lines.append(f"{clock(s['start'])}  {rel}{s['speaker']}: {s['text']}")
    if not segments:
        lines.append("(no speech)")
    return "\n".join(lines) + "\n"


def plan(selected, all_audio, mode, margin, folder=lu.LOGS_DIR, known=None):
    """What to upload: [{"name", "start", "end", "flights", "files": [audio dicts in it], "sources": [names]}].
    mode "flights": a transcript per flight (with margin) of every microphone, for the flights in the recordings
    a selected file is in; "full": a transcript per selected file."""
    if mode == "full":
        return [{"name": os.path.splitext(a["name"])[0] + "__transcript.json", "start": a["start"], "end": a["end"],
                 "flights": [], "files": [a], "sources": [a["name"]]} for a in selected]
    names = {a["name"] for a in selected}
    flights = set()
    for run in vu.runs(all_audio):
        if any(a["name"] in names for a in run):
            first, last = run[0]["start"], run[-1]["end"]
            flights.update(vu.find_flights(first, last, folder) if known is None else
                           [tuple(w) for w in known if w[1] >= first and w[0] <= last])
    clips = []
    for a, b in vu.merge(flights, margin):
        files = [x for x in all_audio if x["end"] > a and x["start"] < b]
        if not files or not any(x["name"] in names for x in files):
            continue        # a flight in a file which was not selected
        a, b = max(a, min(x["start"] for x in files)), min(b, max(x["end"] for x in files))
        if b - a < 1:
            continue
        clips.append({"name": time.strftime(vu.TIME_FMT, time.localtime(a)) + "__transcript.json", "start": a,
                      "end": b, "flights": sorted(w for w in flights if w[1] >= a and w[0] <= b),
                      "files": files, "sources": [x["name"] for x in files]})
    return clips


def make_audio_clips(clip, out_dir):
    """The audio of the clip, a file per microphone, as [(path, label)] (encoded again: cheap for audio).
    Every file starts at the clip start, like the transcript states: a microphone which starts later and a gap
    between its files are filled with silence."""
    out = []
    for name, label in audio_clip_names(clip):
        parts = sorted((x for x in clip["files"] if x["label"] == label), key=lambda x: x["start"])
        channels = max(x.get("channels", 1) for x in parts)
        layout = {1: "mono", 2: "stereo"}.get(channels, f"{channels}c")
        path = os.path.join(out_dir, name)
        inputs = []     # ffmpeg input arguments, a piece of a file or silence, in time order

        def silence(duration):
            inputs.append(["-f", "lavfi", "-t", f"{duration:.3f}", "-i", f"anullsrc=r=48000:cl={layout}"])
        t = clip["start"]
        for x in parts:
            a, b = max(x["start"], t), min(x["end"], clip["end"])
            if b - a < 0.001:
                continue
            if a - t >= 0.001:
                silence(a - t)
            inputs.append(["-ss", f"{a - x['start']:.3f}", "-t", f"{b - a:.3f}", "-i", x["path"]])
            t = b
        if not inputs:
            silence(clip["end"] - clip["start"])
        args = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y"]
        for i in inputs:
            args += i
        filters = "".join(f"[{i}:a:0]aresample=48000,aformat=sample_fmts=fltp:channel_layouts={layout}[a{i}];"
                          for i in range(len(inputs)))
        filters += "".join(f"[a{i}]" for i in range(len(inputs))) + f"concat=n={len(inputs)}:v=0:a=1[out]"
        args += ["-filter_complex", filters, "-map", "[out]", "-c:a", "libopus", "-b:a", "48k", path]
        r = subprocess.run(args, capture_output=True, text=True)
        if r.returncode != 0 or not os.path.exists(path):
            raise RuntimeError(f"ffmpeg: {(r.stderr or 'failed').strip().splitlines()[-1]}")
        out.append((path, label))
    return out


def handled(server):
    with lu.STATE_LOCK:
        return lu.load_state().get("audio", {}).get(lu.server_key(server), {})


def record(server, names, sig_of, result, details, with_audio=False):
    entries = [lu.new_entry(n, result, details) for n in names]

    def change(state):
        done = state.setdefault("audio", {}).setdefault(lu.server_key(server), {})
        for n in names:
            done[n] = {"sig": sig_of.get(n), "result": result, "audio": with_audio}
        state["history"] = (state["history"] + entries)[-lu.HISTORY_SIZE:]
    lu.update_state(change)
    return entries


# --- reviewed transcripts of flights

def edit_path(flight_key):
    return os.path.join(AUDIO_DIR, "edited", re.sub(r"[^\w.@-]", "_", flight_key) + ".json")


def load_edit(flight_key):
    """The reviewed lines of a flight: {"lines": [{start, end, speaker, text, included}], "uploaded": hash of the
    uploaded lines or None}, None when not reviewed."""
    try:
        with open(edit_path(flight_key)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def save_edit(flight_key, lines, uploaded=None):
    path = edit_path(flight_key)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + ".tmp", "w") as f:
        json.dump({"key": flight_key, "saved": time.time(), "uploaded": uploaded, "lines": lines}, f, indent=1,
                  ensure_ascii=False)
    os.replace(path + ".tmp", path)


def remove_edit(flight_key):
    try:
        os.remove(edit_path(flight_key))
    except OSError:
        pass


def included(lines):
    return sorted((s for s in lines if s.get("included", True)), key=lambda s: s["start"])


def lines_hash(lines):
    return hashlib.sha1(json.dumps([[round(s["start"], 2), s["speaker"], s["text"]] for s in included(lines)])
                        .encode()).hexdigest()


def flight_lines(files, start, end, context=0):
    """The transcribed lines of the audio files between start - context and end + context, the ones in
    [start, end) included."""
    return sorted(({**s, "included": start <= s["start"] < end} for a in files if a["transcript"]
                   for s in a["transcript"]["segments"] if start - context <= s["start"] < end + context),
                  key=lambda s: s["start"])


def audio_clip_names(clip):
    """[(file name, label)] of the audio make_audio_clips cuts for the clip."""
    return [(f"{time.strftime(vu.TIME_FMT, time.localtime(clip['start']))}__audio__{label}.opus", label)
            for label in dict.fromkeys(x["label"] for x in clip["files"])]


def transcript_json(clip, segments, speakers, engines, reviewed, audio):
    """The transcript of a clip as the log server reads it (format "paparazzi-transcript", times in Unix seconds):
    only the lines given, so lines left out in the review are not uploaded. audio: the clip its audio is cut from,
    which can start later than the transcript (lines from before it added in the review)."""
    languages = list(dict.fromkeys(a["transcript"].get("language", "") for a in clip["files"] if a["transcript"]))
    return {"format": "paparazzi-transcript", "version": 1, "start": clip["start"], "end": clip["end"],
            "flights": [list(w) for w in clip["flights"]], "speakers": list(dict.fromkeys(speakers)),
            "engine": engines, "language": languages[0] if len(languages) == 1 else "", "reviewed": reviewed,
            "audio": [{"file": name, "label": label.replace("_", " "), "start": audio["start"]}
                      for name, label in audio_clip_names(audio)],
            "lines": [{"start": round(s["start"], 2), "end": round(s["end"], 2), "speaker": s["speaker"],
                       "text": s["text"]} for s in segments]}


def upload_transcript(client, clip, mode, tmp, found, category, when, lines=None):
    """Write the transcript of the clip (the reviewed lines when given) as JSON and upload it; returns what was
    sent. An upload with the same name replaces the earlier one on the server. The audio is always listed, as it can
    be uploaded at another time; the server leaves out what it does not have."""
    audio = clip
    if lines is not None:
        segments = included(lines)
        if segments:    # lines added from around the flight in the review
            clip = dict(clip, start=min(clip["start"], segments[0]["start"]),
                        end=max(clip["end"], segments[-1]["end"]))
    else:
        segments = sorted((s for a in clip["files"] if a["transcript"] for s in a["transcript"]["segments"]
                           if clip["start"] <= s["start"] < clip["end"]), key=lambda s: s["start"])
    # a file without a (valid) transcript, e.g. a microphone not transcribed, adds no speakers
    speakers = [s for a in clip["files"] if a["transcript"] for s in a["transcript"]["speakers"]]
    engines = ", ".join(dict.fromkeys(a["transcript"]["engine"] for a in clip["files"] if a["transcript"]))
    path = os.path.join(tmp, clip["name"])
    with open(path, "w") as f:
        json.dump(transcript_json(clip, segments, speakers, engines, lines is not None, audio), f, indent=1,
                  ensure_ascii=False)
    res = vu.upload_attachment(client, path, clip["name"],
                               f"GCS audio transcript ({', '.join(dict.fromkeys(speakers))}), {when}, "
                               f"{len(segments)} lines, {engines}", found, category)
    return clip["name"] + (" (already there)" if res.get("duplicate") else "")


def upload_audio(server, key, names, mode, margin, settings, with_audio=False, cancel=None, report=print,
                 add_entry=None, folder=None, logs_folder=lu.LOGS_DIR, windows=None, transcript=True, lines=None):
    """Transcribe and upload the audio files with these names, per flight or full (mode "flights" or "full").
    windows: only these flights [(takeoff, landing)] (from the Flights view), the files are then not marked
    uploaded; transcript False: only the audio; lines: the reviewed transcript lines of the flight (one window). Returns "Uploaded" when every clip was uploaded, "Waiting" when
    a flight is not on the server yet, else None."""
    def add(entries):
        for e in entries:
            if add_entry:
                add_entry(e)

    files = scan_audio(folder)
    selected = [a for a in files if a["name"] in names]
    busy = [a["name"] for a in selected if a["recording"]]
    selected = [a for a in selected if not a["recording"]]
    if busy:
        add(lu.new_entry(n, "Skipped", "still being recorded") for n in busy)
    if not selected:
        report("Audio upload: nothing to upload")
        return
    sig_of = {a["name"]: a["sig"] for a in files}
    report("Audio upload: finding the flights...")
    clips = [c for c in plan(selected, [a for a in files if not a["recording"]], mode, margin, logs_folder, windows)
             if vu.overlaps(c, windows)]
    no_flight = [a["name"] for a in selected if not any(a["name"] in c["sources"] for c in clips)]
    if no_flight and windows is None:
        add(record(server, no_flight, sig_of, "No flight", "no flight in the logs of that time (Upload full to upload it)"))
    if not clips:
        report("Audio upload: no flight in the selected audio")
        return None
    needed = list({a["name"]: a for c in clips for a in c["files"]}.values())
    errors = transcribe_files(needed, settings, cancel, report) if transcript and lines is None else {}
    client = lu.Client(server, key)
    try:
        targets, categories = vu.match(client, clips)
    except (OSError, lu.http.client.HTTPException, RuntimeError) as e:
        report(f"Audio upload: stopped, {e}")
        add([lu.new_entry("", "Failed", f"audio flight match: {e}")])
        return None
    category = next((c for c in CATEGORIES if c in categories), None)
    results = {}    # file name: [(ok, text)]
    with tempfile.TemporaryDirectory(prefix="pprz_audio_") as tmp:
        for i, (clip, found) in enumerate(zip(clips, targets)):
            if cancel is not None and cancel.is_set():
                report("Audio upload: stopped")
                break
            failed = [f"{n}: {errors[n]}" for n in clip["sources"] if n in errors]
            if failed:
                ok, text = False, f"{clip['name']}: not transcribed, " + "; ".join(failed)
            elif not found:
                ok, text = None, f"{clip['name']}: flight not on the server yet"
            else:
                try:
                    what = "full recording" if mode == "full" else f"flight with {margin:g} s before and after"
                    when = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(clip['start']))
                    length = f"{clip['end'] - clip['start']:.0f} s"
                    sent = []
                    if transcript:
                        sent.append(upload_transcript(client, clip, mode, tmp, found, category,
                                                      f"{when}, {length} ({what})", lines))
                    if with_audio:
                        report(f"Audio upload: cutting the audio {i + 1}/{len(clips)}...")
                        for audio, label in make_audio_clips(clip, tmp):
                            res = vu.upload_attachment(client, audio, os.path.basename(audio),
                                                       f"GCS audio, {label.replace('_', ' ')}, {when}, {length} ({what}), "
                                                       f"recorded by PprzGCS", found, category)
                            sent.append(os.path.basename(audio) + (" (already there)" if res.get("duplicate") else ""))
                            os.remove(audio)
                    flights = ", ".join(t["label"] or f"flight {t['id']}" for t in found)
                    ok, text = True, f"{' + '.join(sent)} → {flights}"
                except (OSError, lu.http.client.HTTPException, RuntimeError) as e:
                    ok, text = False, f"{clip['name']}: {e}"
            for n in clip["sources"]:
                if n in names:
                    results.setdefault(n, []).append((ok, text))
    uploaded = 0
    for n, outcome in results.items():
        details = "; ".join(t for _, t in outcome)
        if all(ok for ok, _ in outcome):
            uploaded += 1
            add(record(server, [n], sig_of, "Uploaded", details, with_audio) if windows is None else
                [lu.new_entry(n, "Uploaded", details)])
        elif any(ok is False for ok, _ in outcome):
            add([lu.new_entry(n, "Failed", details)])
        else:
            add([lu.new_entry(n, "Waiting", details + " (upload the log, then try again)")])
    report(f"Audio upload: {uploaded}/{len(selected)} audio files uploaded")
    outcomes = [ok for outcome in results.values() for ok, _ in outcome]
    if outcomes and all(outcomes):
        return "Uploaded"
    return "Waiting" if outcomes and None in outcomes and False not in outcomes else None
