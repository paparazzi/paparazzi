# Copyright (C) 2008-2022 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
from PyQt5 import QtCore, QtGui
from programs_conf import *
import os
import utils
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt
from generated.ui_tools_list import Ui_ToolsList

ICON_SIZE = (40, 40)
FAVORITES_GROUP = "favorite_tools"
STAR_STYLE = """
QToolButton { border: none; background: transparent; font-size: 22px; padding: 4px; color: gray; }
QToolButton:checked { color: #e0a000; }
QToolButton:hover, QToolButton:focus { color: #ffc000; }
"""


class ToolRow(QWidget):
    """A tool launch button, with a star inside it to mark the tool as favorite."""

    clicked = QtCore.pyqtSignal(str)
    favorite_changed = QtCore.pyqtSignal()

    def __init__(self, tool: Tool, parent=None):
        super(ToolRow, self).__init__(parent)
        self.name = tool.name
        self.settings_key = "{}/{}".format(FAVORITES_GROUP, tool.name)
        # the user choice overrides the default from the XML file
        self.favorite = utils.get_settings().value(self.settings_key, tool.favorite, bool)

        self.button = QToolButton(self)
        self.button.setAccessibleName(tool.name)
        self.button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.button.clicked.connect(lambda: self.clicked.emit(self.name))

        self.star_button = QToolButton(self.button)
        self.star_button.setCheckable(True)
        self.star_button.setFocusPolicy(Qt.TabFocus)    # a click keeps the focus in the filter
        self.star_button.setStyleSheet(STAR_STYLE)
        self.star_button.setCursor(Qt.PointingHandCursor)
        self.star_button.setChecked(self.favorite)
        self.star_button.toggled.connect(self.set_favorite)
        self.update_star()

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.button)

        # The icon and the name are labels rather than the button's own icon and text,
        # because some styles center the content of the tool buttons.
        icon = QtGui.QIcon(os.path.join(utils.PAPARAZZI_HOME, "data", "pictures", "tools_icons", tool.icon))
        icon_label = QLabel(self.button)
        icon_label.setPixmap(icon.pixmap(QtCore.QSize(*ICON_SIZE)))
        icon_label.setFixedSize(*ICON_SIZE)
        icon_label.setAlignment(Qt.AlignCenter)
        name_label = QLabel(tool.name, self.button)
        name_label.setTextFormat(Qt.PlainText)
        for label in (icon_label, name_label):
            label.setAttribute(Qt.WA_TransparentForMouseEvents)     # let the button handle the clicks

        button_layout = QHBoxLayout(self.button)
        button_layout.setContentsMargins(4, 4, 8, 4)
        button_layout.addWidget(self.star_button)
        button_layout.addWidget(icon_label)
        button_layout.addWidget(name_label)
        button_layout.addStretch()
        # QToolButton ignores its layout in its size hint
        self.star_button.ensurePolished()
        self.button.setMinimumSize(button_layout.sizeHint())

    def set_favorite(self, favorite: bool):
        self.favorite = favorite
        utils.get_settings().setValue(self.settings_key, favorite)
        self.update_star()
        self.favorite_changed.emit()

    def update_star(self):
        self.star_button.setText("\u2605" if self.favorite else "\u2606")
        self.star_button.setToolTip("Remove from favorites" if self.favorite else "Add to favorites")


class ToolMenu(QWidget, Ui_ToolsList):

    tool_clicked = QtCore.pyqtSignal(str)

    def __init__(self):
        super(ToolMenu, self).__init__()
        self.setupUi(self)
        self.setWindowFlags(QtCore.Qt.FramelessWindowHint | QtCore.Qt.Popup)
        self.tools_rows: Dict[str, ToolRow] = {}
        self.filter_lineedit.textChanged.connect(self.filter)
        self.setFocusProxy(self.filter_lineedit)
        # keep the buttons packed at the top when only a few of them are shown
        self.content_widget.layout().setAlignment(Qt.AlignTop)
        self.scrollArea.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)

    def add_tool(self, t: Tool):
        row = ToolRow(t, self.content_widget)
        row.clicked.connect(self.tool_clicked)
        row.favorite_changed.connect(self.sort)
        self.tools_rows[t.name] = row
        self.content_widget.layout().addWidget(row)

    def clear(self):
        for row in self.tools_rows.values():
            self.content_widget.layout().removeWidget(row)
            # removeWidget() does not unparent the row: without this it would
            # stay visible behind the others.
            row.hide()
            row.deleteLater()
        self.tools_rows.clear()

    def sort(self):
        """Favorites first, then by name."""
        layout = self.content_widget.layout()
        rows = sorted(self.tools_rows.values(), key=lambda row: (not row.favorite, row.name.lower()))
        for row in rows:
            layout.removeWidget(row)
        previous = self.filter_lineedit
        for row in rows:
            layout.addWidget(row)
            # keep the keyboard navigation in the displayed order
            QWidget.setTabOrder(previous, row.button)
            QWidget.setTabOrder(row.button, row.star_button)
            previous = row.star_button

    def filter(self, txt: str):
        for name, row in self.tools_rows.items():
            row.setVisible(txt.lower() in name.lower())

    def keyPressEvent(self, e: QtGui.QKeyEvent) -> None:
        if e.key() == Qt.Key_Escape:
            self.releaseMouse()
            self.close()

    def show(self) -> None:
        self.filter_lineedit.clear()
        self.sort()
        self.fit_width()
        super(ToolMenu, self).show()

    def fit_width(self):
        """Make the menu wide enough for the longest tool name, and keep it inside the screen."""
        self.scrollArea.setMinimumWidth(self.content_widget.sizeHint().width()
                                        + self.scrollArea.verticalScrollBar().sizeHint().width()
                                        + 2 * self.scrollArea.frameWidth())
        self.adjustSize()
        screen = QtGui.QGuiApplication.screenAt(self.pos()) or QtGui.QGuiApplication.primaryScreen()
        area = screen.availableGeometry()
        x = max(area.left(), min(self.x(), area.right() - self.width() + 1))
        y = max(area.top(), min(self.y(), area.bottom() - self.height() + 1))
        self.move(x, y)
