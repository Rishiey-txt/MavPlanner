"""Survey marks and MAVROS connections for search and rescue."""

import re
import time

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QAbstractItemView, QDialog, QFormLayout, QLabel, QLineEdit, QMessageBox,
    QPushButton, QScrollArea, QSpinBox, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from .ros import RosWorker


def response_namespaces(values, survey_namespace):
    """Validate that each aircraft has a distinct ROS namespace."""
    names = ['/' + value.strip().strip('/') for value in values]
    if any(not re.fullmatch(r'(?:/[a-zA-Z_][a-zA-Z_0-9]*)+', name) for name in names):
        raise ValueError('Enter a valid MAVROS namespace for each response drone.')
    if len(set(names)) != len(names) or survey_namespace in names:
        raise ValueError('Use a different MAVROS namespace for each aircraft.')
    return names


def survey_mark(snapshot, now):
    if (not snapshot.get('connected') or now - snapshot.get('last_state', 0) > 3 or
            snapshot.get('mode') != 'AUTO' or not snapshot.get('armed') or
            snapshot.get('landed') != 2 or not snapshot.get('mission') or
            (snapshot.get('fix_type') or 0) < 3 or now - snapshot.get('last_fix', 0) > 3):
        return None
    return snapshot.get('position')


class RescuePanel(QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle('Search and rescue')
        self.resize(600, 450)
        self.connections = {}
        self.marks = []
        layout = QVBoxLayout(self)
        configure = QPushButton('Configure response drones…')
        configure.clicked.connect(self.configure)
        layout.addWidget(configure)
        self.status = QLabel('No response drones configured')
        layout.addWidget(self.status)
        limits = QFormLayout()
        self.point_limit = QSpinBox()
        self.point_limit.setRange(1, 999)
        self.point_limit.setValue(20)
        limits.addRow('Survey mark limit', self.point_limit)
        layout.addLayout(limits)
        self.table = QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(['Order', 'Latitude', 'Longitude'])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.table)
        clear = QPushButton('Clear survey marks')
        clear.clicked.connect(self.clear_marks)
        layout.addWidget(clear)
        timer = QTimer(self)
        timer.timeout.connect(self.refresh_connections)
        timer.start(500)

    def refresh_connections(self):
        if not self.connections:
            self.status.setText('No response drones configured')
            return
        rows = []
        now = time.monotonic()
        for index, (namespace, (worker, limit)) in enumerate(self.connections.items(), 1):
            with worker.node.lock:
                snapshot = dict(worker.node.data)
            connected = snapshot['connected'] and now - snapshot['last_state'] <= 3
            state = (snapshot['mode'] or 'Connected') if connected else 'Waiting for MAVROS'
            rows.append(f'Response {index} · {namespace} · {state} · {limit} points max')
        self.status.setText('\n'.join(rows))

    def configure(self):
        dialog = QDialog(self)
        dialog.setWindowTitle('Response drone MAVROS connections')
        dialog.resize(460, 360)
        layout = QVBoxLayout(dialog)
        settings = QFormLayout()
        count = QSpinBox()
        count.setRange(0, 16)
        count.setValue(len(self.connections))
        settings.addRow('Response drone count', count)
        layout.addLayout(settings)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        rows = QWidget()
        form = QFormLayout(rows)
        scroll.setWidget(rows)
        layout.addWidget(scroll)
        fields = []
        existing = list(self.connections.items())

        def set_fields(size):
            while len(fields) > size:
                _, _, row = fields.pop()
                form.removeRow(row)
            while len(fields) < size:
                index = len(fields)
                name, limit = ('', 1)
                if index < len(existing):
                    name, (_, limit) = existing[index]
                field = QLineEdit(name)
                points = QSpinBox()
                points.setRange(1, 999)
                points.setValue(limit)
                row = QFormLayout()
                row.addRow('MAVROS namespace', field)
                row.addRow('Maximum points', points)
                form.addRow(f'Response {index + 1}', row)
                fields.append((field, points, row))

        count.valueChanged.connect(set_fields)
        set_fields(count.value())
        save = QPushButton('Connect')
        layout.addWidget(save)

        def apply():
            try:
                names = response_namespaces([field.text() for field, _, _ in fields],
                                            self.parent().worker.node.prefix)
                self.set_connections(dict(zip(names, [limit.value() for _, limit, _ in fields])))
            except Exception as error:
                QMessageBox.warning(dialog, 'Response drones', str(error))
                return
            dialog.accept()

        save.clicked.connect(apply)
        dialog.exec_()

    def set_connections(self, requested):
        added = {}
        try:
            for name in requested.keys() - self.connections.keys():
                # Encode the full namespace without collisions from nested paths.
                node_name = 'mavplanner_response_' + name.encode().hex()
                added[name] = RosWorker(name, lambda _: None, node_name=node_name)
        except Exception:
            for worker in added.values():
                worker.close()
            raise
        for name in self.connections.keys() - requested.keys():
            self.connections[name][0].close()
        self.connections = {name: (added[name] if name in added else self.connections[name][0], limit)
                            for name, limit in requested.items()}
        self.refresh_connections()

    def trigger(self, snapshot):
        point = survey_mark(snapshot, time.monotonic())
        if point is None:
            self.parent().fail('Wait for the survey drone to fly its AUTO mission with a current 3D GPS fix.')
            return
        if len(self.marks) >= self.point_limit.value():
            self.parent().fail('Survey mark limit reached.')
            return
        row = len(self.marks)
        self.marks.append(point)
        self.table.insertRow(row)
        for col, value in enumerate((str(row + 1), f'{point.lat:.7f}', f'{point.lon:.7f}')):
            self.table.setItem(row, col, QTableWidgetItem(value))
        self.parent().message(f'Survey mark {row + 1} queued')

    def clear_marks(self):
        if self.marks and QMessageBox.question(self, 'Clear survey marks',
                                               'Clear all queued survey marks?') == QMessageBox.Yes:
            self.marks.clear()
            self.table.setRowCount(0)
