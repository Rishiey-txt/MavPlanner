"""Small input widgets shared by the main window and the connection dialog."""
from PyQt5.QtCore import QEvent
from PyQt5.QtGui import QClipboard, QKeySequence
from PyQt5.QtWidgets import QApplication, QDoubleSpinBox, QLineEdit, QMessageBox, QSpinBox


class PasteableDoubleSpinBox(QDoubleSpinBox):
    """Numeric input that reliably accepts clipboard text on Ubuntu/Qt."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.lineEdit().installEventFilter(self)

    def eventFilter(self, watched, event):
        if watched is self.lineEdit() and event.type() == QEvent.KeyPress and event.matches(QKeySequence.Paste):
            text = QApplication.clipboard().text().strip().replace(',', '.')
            try:
                self.setValue(float(text))
                return True
            except ValueError:
                return False
        return super().eventFilter(watched, event)


class PasteableSpinBox(QSpinBox):
    """Integer input that reliably accepts clipboard text on Ubuntu/Qt."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.lineEdit().installEventFilter(self)

    def eventFilter(self, watched, event):
        if watched is self.lineEdit() and event.type() == QEvent.KeyPress and event.matches(QKeySequence.Paste):
            text = QApplication.clipboard().text().strip()
            try:
                self.setValue(int(float(text.replace(',', '.'))))
                return True
            except ValueError:
                return False
        return super().eventFilter(watched, event)


class CoordinateLineEdit(QLineEdit):
    """Read the desktop clipboard explicitly for SITL coordinates."""
    def clipboard_text(self):
        clipboard = QApplication.clipboard()
        return (clipboard.text(QClipboard.Clipboard).strip() or
                clipboard.text(QClipboard.Selection).strip())

    def paste_coordinate(self):
        text = self.clipboard_text()
        if not text:
            QMessageBox.warning(self, 'Paste coordinate',
                                'The desktop clipboard is empty. Copy a coordinate, then try again.')
            return
        self.setText(text)

    def keyPressEvent(self, event):
        if event.matches(QKeySequence.Paste):
            self.paste_coordinate()
            return
        super().keyPressEvent(event)
