# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""Review the transcript of a flight before it is uploaded (Flights view of the log upload).

Shows the transcribed lines of the flight with the margin, and the lines around it (context, unticked): tick lines
to extend the transcript, untick them to leave them out, edit the speaker or the text, add or delete lines, play a
line (only the channel of its speaker). The preview is the text which is uploaded. Word fixes in the edited
lines are offered as fixes for the next transcripts when saving (vocabulary.py). Saved per flight
(audio_upload.save_edit), used by Complete; "Save and upload" uploads it right away.
"""
import subprocess
import time

from PyQt5 import QtCore
from PyQt5.QtGui import QBrush, QColor
from PyQt5.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QLabel, QSpinBox, QPushButton, QTableWidget,
                             QTableWidgetItem, QHeaderView, QPlainTextEdit, QSplitter, QMessageBox, QAbstractItemView)

import audio_upload as au
import vocabulary

COLS = ("", "Time", "T", "Speaker", "Text", "")
GREY = QColor("#9e9e9e")


class TranscriptDialog(QDialog):
    upload_requested = QtCore.pyqtSignal(str)    # flight key
    transcribe_requested = QtCore.pyqtSignal(str)    # flight key: transcribe its audio again

    def __init__(self, flight, margin, parent=None):
        super().__init__(parent)
        self.flight = flight
        self.start, self.end = flight["takeoff"] - margin, flight["landing"] + margin
        self.player = None
        self.dirty = False
        self.filling = False
        self.setWindowTitle(f"Transcript of the flight of {time.strftime('%d %b %H:%M', time.localtime(flight['takeoff']))}")
        self.resize(1100, 700)
        edit = au.load_edit(flight["key"])
        self.lines = edit["lines"] if edit else au.flight_lines(flight["audio"], self.start, self.end, 300)

        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        info = QLabel(f"{flight['aircraft']} · takeoff {time.strftime('%H:%M:%S', time.localtime(flight['takeoff']))}, "
                      f"landing {time.strftime('%H:%M:%S', time.localtime(flight['landing']))} · "
                      + ("reviewed" if edit else "as transcribed")
                      + ". Ticked lines are uploaded; grey lines are around the flight.")
        info.setWordWrap(True)
        top.addWidget(info, 1)
        top.addWidget(QLabel("Show around the flight"))
        self.context_spin = QSpinBox()
        self.context_spin.setRange(0, 60)
        self.context_spin.setValue(5)
        self.context_spin.setSuffix(" min")
        self.context_spin.setToolTip("Transcribed lines shown before and after the flight (with the margin), to tick")
        self.context_spin.valueChanged.connect(self.add_context)
        top.addWidget(self.context_spin)
        layout.addLayout(top)

        split = QSplitter(QtCore.Qt.Vertical)
        self.table = QTableWidget(0, len(COLS))
        self.table.setHorizontalHeaderLabels(COLS)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.DoubleClicked | QAbstractItemView.EditKeyPressed
                                   | QAbstractItemView.AnyKeyPressed)
        header = self.table.horizontalHeader()
        for col in (0, 1, 2, 3, 5):
            header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.Stretch)
        self.table.itemChanged.connect(self.item_changed)
        split.addWidget(self.table)
        self.preview = QPlainTextEdit()
        self.preview.setReadOnly(True)
        self.preview.setToolTip("The text which is uploaded")
        split.addWidget(self.preview)
        split.setSizes([480, 200])
        layout.addWidget(split, 1)

        actions = QHBoxLayout()
        for text, tip, slot in (
                ("Include", "Upload the selected lines", lambda: self.set_included(True)),
                ("Leave out", "Do not upload the selected lines", lambda: self.set_included(False)),
                ("Add line", "Add a line after the selected one, to type what was said", self.add_line),
                ("Delete", "Delete the selected lines from the review", self.delete_lines),
                ("Whole recording", "Show and include every line of the recording(s) around this flight, from the "
                 "start to the end of the microphone recording", self.whole_recording),
                ("Reset", "Start again from the transcription (your edits are lost)", self.reset),
                ("Transcribe again", "Transcribe the audio of this flight again, with the model of the Settings "
                 "(your edits are lost), and review it again", self.transcribe_again)):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            actions.addWidget(b)
        actions.addStretch(1)
        self.save_button = QPushButton("Save")
        self.save_button.setToolTip("Keep this review for the flight: Complete uploads it")
        self.save_button.clicked.connect(self.save)
        self.upload_button = QPushButton("Save and upload")
        self.upload_button.setToolTip("Keep this review and upload it now (again when it was uploaded before)")
        self.upload_button.clicked.connect(self.save_and_upload)
        close = QPushButton("Close")
        close.clicked.connect(self.close)
        for b in (self.save_button, self.upload_button, close):
            actions.addWidget(b)
        layout.addLayout(actions)
        self.fill()

    # --- table

    def fill(self):
        self.filling = True
        self.lines.sort(key=lambda s: s["start"])
        self.table.setRowCount(0)
        for i, s in enumerate(self.lines):
            self.table.insertRow(i)
            check = QTableWidgetItem()
            check.setFlags(QtCore.Qt.ItemIsUserCheckable | QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
            check.setCheckState(QtCore.Qt.Checked if s.get("included", True) else QtCore.Qt.Unchecked)
            d = s["start"] - self.flight["takeoff"]
            m, sec = divmod(int(abs(d)), 60)
            cells = [check, QTableWidgetItem(time.strftime("%H:%M:%S", time.localtime(s["start"]))),
                     QTableWidgetItem(f"{'-' if d < 0 else '+'}{m:02d}:{sec:02d}"),
                     QTableWidgetItem(s["speaker"]), QTableWidgetItem(s["text"])]
            for col in (1, 2):
                cells[col].setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
            for col, item in enumerate(cells):
                if not s.get("included", True):
                    item.setForeground(QBrush(GREY))
                self.table.setItem(i, col, item)
            play = QPushButton("▶")
            play.setToolTip("Play this line" + (" (only this speaker's microphone)" if self.channel(s) is not None else ""))
            play.setMaximumWidth(36)
            play.clicked.connect(lambda _, s=s: self.play(s))
            self.table.setCellWidget(i, 5, play)
        self.filling = False
        self.update_preview()
        first = next((i for i, s in enumerate(self.lines) if s.get("included", True)), None)
        if first is not None:
            self.table.scrollToItem(self.table.item(first, 0), QAbstractItemView.PositionAtTop)

    def item_changed(self, item):
        if self.filling:
            return
        s = self.lines[item.row()]
        if item.column() == 0:
            s["included"] = item.checkState() == QtCore.Qt.Checked
            self.fill_row_colors(item.row())
        elif item.column() == 3:
            s["speaker"] = item.text().strip()
        elif item.column() == 4:
            s.setdefault("heard", s["text"])     # what was transcribed, to learn the fixes from
            s["text"] = item.text().strip()
        self.changed()

    def fill_row_colors(self, row):
        self.filling = True
        brush = QBrush(GREY) if not self.lines[row].get("included", True) else QBrush(self.palette().text().color())
        for col in range(5):
            self.table.item(row, col).setForeground(brush)
        self.filling = False

    def selected_rows(self):
        return sorted({i.row() for i in self.table.selectionModel().selectedRows()})

    def set_included(self, on):
        for row in self.selected_rows():
            self.table.item(row, 0).setCheckState(QtCore.Qt.Checked if on else QtCore.Qt.Unchecked)

    def add_line(self):
        rows = self.selected_rows()
        if rows:
            ref = self.lines[rows[-1]]
            new = {"start": ref["end"], "end": ref["end"] + 1, "speaker": ref["speaker"], "text": "", "included": True}
        else:
            new = {"start": self.flight["takeoff"], "end": self.flight["takeoff"] + 1,
                   "speaker": ", ".join(self.flight["audio"][0]["speakers"]) if self.flight["audio"] else "",
                   "text": "", "included": True}
        self.lines.append(new)
        self.changed()
        self.fill()
        row = self.lines.index(new)
        self.table.selectRow(row)
        self.table.editItem(self.table.item(row, 4))

    def delete_lines(self):
        for row in reversed(self.selected_rows()):
            del self.lines[row]
        self.changed()
        self.fill()

    def add_context(self):
        """Show the transcribed lines in the new context which are not in the review yet (unticked)."""
        context = self.context_spin.value() * 60
        known = {(round(s["start"], 2), s["speaker"]) for s in self.lines}
        for s in au.flight_lines(self.flight["audio"], self.start, self.end, context):
            if (round(s["start"], 2), s["speaker"]) not in known and not self.start <= s["start"] < self.end:
                self.lines.append(dict(s, included=False))
        self.fill()

    def whole_recording(self):
        """Every line of the recordings the flight's audio files are part of (contiguous files), all included."""
        import video_upload as vu
        names = {a["name"] for a in self.flight["audio"]}
        files = [a for run in vu.runs([a for a in au.scan_audio() if not a["recording"]])
                 if any(a["name"] in names for a in run) for a in run]
        missing = [a["name"] for a in files if not a["transcript"]]
        if missing:
            QMessageBox.information(self, "Whole recording", "Not transcribed yet (press Transcribe in On this computer "
                                    "first):\n" + "\n".join(missing))
        known = {(round(s["start"], 2), s["speaker"]) for s in self.lines}
        for s in au.flight_lines(files, float("-inf"), float("inf")):
            if (round(s["start"], 2), s["speaker"]) not in known:
                self.lines.append(dict(s, included=True))
        for s in self.lines:
            s["included"] = True
        self.flight = dict(self.flight, audio=list({a["name"]: a for a in self.flight["audio"] + files}.values()))
        self.changed()
        self.fill()

    def reset(self):
        if QMessageBox.question(self, "Reset the review", "Start again from the transcription? Your edits are lost.") \
                != QMessageBox.Yes:
            return
        au.remove_edit(self.flight["key"])
        self.lines = au.flight_lines(self.flight["audio"], self.start, self.end, self.context_spin.value() * 60)
        self.dirty = False
        self.fill()

    def transcribe_again(self):
        if QMessageBox.question(self, "Transcribe again",
                                "Transcribe the audio of this flight again, with the model of the Settings? Your "
                                "edits are lost. The review opens again once it is transcribed.") != QMessageBox.Yes:
            return
        au.remove_edit(self.flight["key"])
        self.dirty = False
        self.transcribe_requested.emit(self.flight["key"])
        self.close()

    # --- preview, play, save

    def text(self):
        segments = au.included(self.lines)
        start = min([self.start] + [s["start"] for s in segments])
        end = max([self.end] + [s["end"] for s in segments])
        speakers = [sp for a in self.flight["audio"] if a["transcript"] for sp in a["transcript"]["speakers"]]
        engines = ", ".join(dict.fromkeys(a["transcript"]["engine"] for a in self.flight["audio"] if a["transcript"]))
        return au.format_transcript(segments, start, end, speakers, engines, "Flight transcript (reviewed)",
                                    [(self.flight["takeoff"], self.flight["landing"])])

    def update_preview(self):
        bar = self.preview.verticalScrollBar().value()
        self.preview.setPlainText(self.text())
        self.preview.verticalScrollBar().setValue(bar)

    def changed(self):
        self.dirty = True
        self.update_preview()

    def file_of(self, s):
        return next((a for a in self.flight["audio"] if a["start"] <= s["start"] < a["end"]), None)

    def channel(self, s):
        a = self.file_of(s)
        if a and a["channels"] > 1 and len(a["speakers"]) == a["channels"] and s["speaker"] in a["speakers"]:
            return a["speakers"].index(s["speaker"])
        return None

    def play(self, s):
        a = self.file_of(s)
        if a is None:
            return
        if self.player is not None and self.player.poll() is None:
            self.player.terminate()
        offset = max(s["start"] - a["start"] - 0.3, 0)
        args = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", "-ss", f"{offset:.2f}",
                "-t", f"{s['end'] - s['start'] + 0.6:.2f}"]
        c = self.channel(s)
        if c is not None:
            args += ["-af", f"pan=mono|c0=c{c}"]
        try:
            self.player = subprocess.Popen(args + [a["path"]], stdin=subprocess.DEVNULL)
        except OSError:
            QMessageBox.warning(self, "Play", "ffplay is not installed")

    def learn(self):
        """Offer the word fixes of the edited lines for the next transcriptions (vocabulary.py)."""
        known = vocabulary.load_fixes()
        found = {}
        for s in self.lines:
            if "heard" in s and s["heard"] != s["text"]:
                for heard, meant in vocabulary.learn(s["heard"], s["text"]):
                    if known.get(heard.lower()) != meant:
                        found[heard] = meant
                s["heard"] = s["text"]      # asked once per edit
        if not found:
            return
        listing = "\n".join(f"{a}  →  {b}" for a, b in found.items())
        if QMessageBox.question(self, "Learn these fixes", "Apply these fixes to the next transcripts as well? "
                                "The corrected words are also given to the transcription as hints.\n\n" + listing) \
                == QMessageBox.Yes:
            vocabulary.save_fixes(found)

    def save(self):
        self.learn()
        edit = au.load_edit(self.flight["key"])
        au.save_edit(self.flight["key"], self.lines, edit.get("uploaded") if edit else None)
        self.dirty = False

    def save_and_upload(self):
        self.save()
        self.upload_requested.emit(self.flight["key"])
        self.accept()

    def closeEvent(self, event):
        if self.player is not None and self.player.poll() is None:
            self.player.terminate()
        if self.dirty:
            answer = QMessageBox.question(self, "Save the review", "Save your changes to the transcript?",
                                          QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel)
            if answer == QMessageBox.Cancel:
                event.ignore()
                return
            if answer == QMessageBox.Save:
                self.save()
        event.accept()

    def reject(self):     # Escape: the same questions as closing
        self.close()
