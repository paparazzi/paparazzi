# Copyright (C) 2026 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
"""The dialog of Clean up and Delete in the log upload tab (cleanup.py): the files with their size, age and whether
they are on the log server, to tick, then deleted permanently after a confirmation.

Clean up lists what is on the server and older than a number of days, all ticked. Delete lists the selected logs,
videos, audio or flights: the ones on the server ticked, the others unticked with a warning.
"""
import threading
import time

from PyQt5 import QtCore
from PyQt5.QtGui import QBrush, QColor
from PyQt5.QtWidgets import (QSizePolicy, QDialog, QVBoxLayout, QHBoxLayout, QLabel, QSpinBox, QPushButton, QTableWidget,
                             QTableWidgetItem, QHeaderView, QMessageBox, QAbstractItemView)

import cleanup
import log_upload as lu
import utils

RED, GREEN = QColor(lu.STATE_COLORS["Failed"]), QColor(lu.STATE_COLORS["Ready"])


class CleanupDialog(QDialog):
    scanned = QtCore.pyqtSignal(object)
    deleted = QtCore.pyqtSignal(list)     # history entries

    def __init__(self, server, margin, select=None, parent=None):
        """select: None for Clean up, else a function (items, flights) -> the items to delete."""
        super().__init__(parent)
        self.server, self.margin, self.select = server, margin, select
        self.items = []
        self.shown = []
        self.setWindowTitle("Clean up" if select is None else "Delete")
        self.resize(950, 560)
        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        self.info = QLabel("Reading the logs folder...")
        self.info.setWordWrap(True)
        self.info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        top.addWidget(self.info, 1)
        self.days_spin = QSpinBox()
        self.days_spin.setRange(0, 3650)
        self.days_spin.setPrefix("older than ")
        self.days_spin.setSuffix(" days")
        self.days_spin.setValue(utils.get_settings().value("log_upload/cleanup_days", 30, int))
        self.days_spin.setToolTip("Only files not changed for this many days")
        self.days_spin.valueChanged.connect(self.fill)
        self.days_spin.setVisible(select is None)
        top.addWidget(self.days_spin)
        layout.addLayout(top)

        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(["", "Kind", "File", "Size", "Changed", "Server"])
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        header = self.table.horizontalHeader()
        for col in (0, 1, 3, 4):
            header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.Stretch)
        header.setSectionResizeMode(5, QHeaderView.ResizeToContents)
        self.table.itemChanged.connect(self.update_total)
        layout.addWidget(self.table, 1)

        bottom = QHBoxLayout()
        for text, on in (("Tick all", True), ("Untick all", False)):
            b = QPushButton(text)
            b.clicked.connect(lambda _, on=on: self.tick_all(on))
            bottom.addWidget(b)
        self.total = QLabel("")
        self.total.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        bottom.addWidget(self.total, 1)
        self.delete_button = QPushButton("Delete")
        self.delete_button.setEnabled(False)
        self.delete_button.setMinimumWidth(self.delete_button.fontMetrics().horizontalAdvance("Delete 9999 (999.9 MB)") + 24)
        self.delete_button.clicked.connect(self.delete)
        cancel = QPushButton("Cancel")
        cancel.clicked.connect(self.reject)
        bottom.addWidget(self.delete_button)
        bottom.addWidget(cancel)
        layout.addLayout(bottom)

        self.scanned.connect(self.handle_scanned)
        threading.Thread(target=self.scan, daemon=True).start()

    def scan(self):
        try:
            items, flights = cleanup.collect(self.server, self.margin)
            self.scanned.emit((items, flights))
        except Exception as e:     # not to lose the thread silently
            self.scanned.emit(str(e))

    def handle_scanned(self, result):
        if isinstance(result, str):
            self.info.setText(f"Cannot read the logs folder: {result}")
            return
        items, flights = result
        self.items = items if self.select is None else self.select(items, flights)
        self.fill()

    def fill(self):
        if self.select is None:
            self.shown = [i for i in cleanup.older_than(self.items, self.days_spin.value()) if i["uploaded"]]
            self.info.setText("Files which are on the log server (or empty videos) and were not changed for the "
                              "number of days. They are deleted from this computer, not from the server.")
        else:
            self.shown = list(self.items)
            local = sum(not i["uploaded"] for i in self.shown)
            self.info.setText("The files of the selection. Files which are on the log server are ticked"
                              + (f"; {local} not on the server, unticked: they are lost when deleted." if local else "."))
        self.shown.sort(key=lambda i: (i["kind"], i["name"]), reverse=False)
        self.table.blockSignals(True)
        self.table.setRowCount(0)
        for row, i in enumerate(self.shown):
            self.table.insertRow(row)
            check = QTableWidgetItem()
            check.setFlags(QtCore.Qt.ItemIsUserCheckable | QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable)
            check.setCheckState(QtCore.Qt.Checked if i["uploaded"] else QtCore.Qt.Unchecked)
            files = "\n".join(i["paths"])
            cells = [check, QTableWidgetItem(i["kind"]), QTableWidgetItem(i["name"]),
                     QTableWidgetItem(lu.human_size(i["size"])),
                     QTableWidgetItem(time.strftime("%Y-%m-%d", time.localtime(i["mtime"])) if i["mtime"] else "-"),
                     QTableWidgetItem(("✓ " if i["uploaded"] else "✖ ") + i["why"])]
            cells[2].setToolTip(files)
            cells[3].setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            cells[5].setForeground(QBrush(GREEN if i["uploaded"] else RED))
            for col, cell in enumerate(cells):
                self.table.setItem(row, col, cell)
        self.table.blockSignals(False)
        self.update_total()

    def ticked(self):
        return [i for row, i in enumerate(self.shown)
                if self.table.item(row, 0).checkState() == QtCore.Qt.Checked]

    def tick_all(self, on):
        for row in range(self.table.rowCount()):
            self.table.item(row, 0).setCheckState(QtCore.Qt.Checked if on else QtCore.Qt.Unchecked)

    def update_total(self, *_):
        ticked = self.ticked()
        size = sum(i["size"] for i in ticked)
        local = sum(not i["uploaded"] for i in ticked)
        self.total.setText(f"{len(ticked)} of {len(self.shown)} ticked, {lu.human_size(size)}"
                           + (f" · <span style='color:{RED.name()}'>{local} not on the server</span>" if local else ""))
        self.delete_button.setText(f"Delete {len(ticked)} ({lu.human_size(size)})" if ticked else "Delete")
        self.delete_button.setEnabled(bool(ticked))

    def delete(self):
        ticked = self.ticked()
        local = [i for i in ticked if not i["uploaded"]]
        files = sum(len(i["paths"]) for i in ticked)
        text = (f"Permanently delete {files} file(s), {lu.human_size(sum(i['size'] for i in ticked))}, from this "
                f"computer? This cannot be undone.")
        if local:
            text += (f"\n\n{len(local)} of them are NOT on the log server and are lost:\n"
                     + "\n".join(f"  {i['name']} ({i['why']})" for i in local[:10])
                     + ("\n  ..." if len(local) > 10 else ""))
        box = QMessageBox(QMessageBox.Warning if local else QMessageBox.Question, "Delete", text,
                          QMessageBox.Yes | QMessageBox.Cancel, self)
        box.button(QMessageBox.Yes).setText("Delete")
        box.setDefaultButton(QMessageBox.Cancel)
        if box.exec_() != QMessageBox.Yes:
            return
        if self.select is None:
            settings = utils.get_settings()
            settings.setValue("log_upload/cleanup_days", self.days_spin.value())
            settings.sync()
        self.deleted.emit(cleanup.delete(ticked, self.server, report=lambda _: None))
        self.accept()
