from __future__ import annotations

from datetime import datetime

from PySide6.QtGui import QTextCursor
from PySide6.QtWidgets import (
    QHBoxLayout,
    QPushButton,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


class ConsolePanel(QWidget):
    def __init__(self, max_lines: int = 1200, collapsed: bool = False) -> None:
        super().__init__()
        self.max_lines = max_lines
        self._collapsed = False

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(6)

        toolbar = QHBoxLayout()
        self.toggle_button = QPushButton("Hide Console")
        self.clear_button = QPushButton("Clear")
        toolbar.addWidget(self.toggle_button)
        toolbar.addStretch(1)
        toolbar.addWidget(self.clear_button)
        root.addLayout(toolbar)

        self.output = QTextEdit()
        self.output.setReadOnly(True)
        self.output.setObjectName("consoleOutput")
        root.addWidget(self.output)

        self.toggle_button.clicked.connect(self.toggle)
        self.clear_button.clicked.connect(self.output.clear)
        if collapsed:
            self.toggle()

    def append_line(self, level: str, message: str) -> None:
        stamp = datetime.now().strftime("%H:%M:%S")
        self.output.append(f"[{stamp}] [{level}] {message}")
        document = self.output.document()
        while document.blockCount() > self.max_lines:
            cursor = self.output.textCursor()
            cursor.movePosition(QTextCursor.Start)
            cursor.select(QTextCursor.BlockUnderCursor)
            cursor.removeSelectedText()
            cursor.deleteChar()

    def toggle(self) -> None:
        self._collapsed = not self._collapsed
        self.output.setVisible(not self._collapsed)
        self.toggle_button.setText("Show Console" if self._collapsed else "Hide Console")
