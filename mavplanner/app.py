"""Desktop entry point for MavPlanner."""
import argparse
import sys
import time
import os
import subprocess
import tempfile
import re
from collections import deque
from datetime import datetime
from pathlib import Path
from math import isfinite

from PyQt5.QtCore import QEvent, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QClipboard, QKeySequence
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QFormLayout,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QPlainTextEdit, QShortcut, QSpinBox, QStackedWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
    QInputDialog,
)

from .map import MapCanvas, TILE_URLS
from .eta import estimate
from .mission import Boundary, Point, CHANGE_SPEED, build_mission, compare, controller_rows, distance, generate_grid, parse_kml, read_waypoints, split_home, survey_duration, write_waypoints
from .flight_data import auto_serial_device, battery_needed, detected_serial_ports, terrain_altitude
from .rescue import RescuePanel
from .ros import RosWorker


class Bridge(QObject):
    telemetry = pyqtSignal(dict)
    result = pyqtSignal(str)
    verify = pyqtSignal(object, int)
    auto_options = pyqtSignal(object, object)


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


class Window(QMainWindow):
    def __init__(self, namespace=''):
        super().__init__()
        self.setWindowTitle('MavPlanner')
        self.resize(1380, 860)
        self.undo_shortcut = QShortcut(QKeySequence.Undo, self)
        self.undo_shortcut.activated.connect(self.undo)
        self.bridge = Bridge()
        self.bridge.telemetry.connect(self.telemetry)
        self.bridge.result.connect(self.message)
        self.bridge.verify.connect(self._verify_ui)
        self.bridge.auto_options.connect(self._start_auto_option_read)
        self.worker = RosWorker(namespace or 'mavros', self.bridge.telemetry.emit)
        self.rescue = RescuePanel(self)
        self.snapshot = {}
        self.fc_params = {}
        self.params_requested = False
        self.telemetry_requested = False
        self.last_param_request = 0
        self.boundary = None
        self.imported_mission = None
        self.imported_rows = None
        self.uploaded = False
        self.upload_pending = False
        self.upload_version = None
        self.grid_generated = False
        self.route_home = None
        self.battery_samples = deque(maxlen=300)
        self.last_battery_armed = False
        self.owned = []
        self.connection_type = 'External MAVROS'
        self.pending_command = None
        self.last_warning = ''
        self.last_flight_state = None
        self.sim_dir = None
        self.build_ui()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)

    def button(self, text, action, parent):
        button = QPushButton(text)
        button.clicked.connect(action)
        parent.addWidget(button)
        return button

    def build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        column = QVBoxLayout(root)
        header = QHBoxLayout()
        title = QLabel('MAVPLANNER')
        title.setObjectName('brand')
        header.addWidget(title)
        self.connection = QLabel('Connecting to MAVROS')
        header.addWidget(self.connection, 1)
        basemap_label = QLabel('Basemap')
        basemap_choice = QComboBox()
        basemap_choice.addItems(TILE_URLS.keys())
        basemap_label.setBuddy(basemap_choice)
        basemap_choice.setToolTip('Satellite imagery from Esri World Imagery.')
        header.addWidget(basemap_label)
        header.addWidget(basemap_choice)
        self.button('Connect', self.connect_dialog, header)
        self.button('Disconnect', self.disconnect, header)
        column.addLayout(header)
        row = QHBoxLayout()
        column.addLayout(row, 1)
        map_panel = QWidget()
        map_layout = QHBoxLayout(map_panel)
        map_layout.setContentsMargins(0, 0, 0, 0)
        self.map = MapCanvas()
        self.map.on_edit = self.manual_plan_changed
        map_layout.addWidget(self.map, 1)
        zoom_controls = QVBoxLayout()
        zoom_controls.setContentsMargins(0, 0, 0, 0)
        zoom_in = self.button('+', self.map.zoom_in, zoom_controls)
        zoom_out = self.button('−', self.map.zoom_out, zoom_controls)
        zoom_in.setToolTip('Zoom in')
        zoom_out.setToolTip('Zoom out')
        zoom_controls.addStretch(1)
        map_layout.addLayout(zoom_controls)
        map_column = QVBoxLayout()
        map_column.addWidget(map_panel, 1)
        satellite_credit = QLabel(
            '<a href="https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9">'
            'Esri World Imagery</a> · Esri, Vantor, Earthstar Geographics, and the GIS User Community')
        satellite_credit.setOpenExternalLinks(True)
        satellite_credit.setWordWrap(True)
        satellite_credit.hide()
        map_column.addWidget(satellite_credit)
        row.addLayout(map_column, 3)

        def change_basemap(name):
            self.map.set_basemap(name)
            satellite_credit.setVisible(name == 'Satellite')

        basemap_choice.currentTextChanged.connect(change_basemap)
        side = QVBoxLayout()
        row.addLayout(side, 2)
        tabs = QHBoxLayout()
        def select_view(index):
            self.stack.setCurrentIndex(index)
            self.map.set_view_mode('plan' if index == 0 else 'fly')

        self.button('Plan', lambda: select_view(0), tabs)
        self.button('Fly', lambda: select_view(1), tabs)
        self.button('Follow aircraft', self.follow, tabs)
        side.addLayout(tabs)
        self.stack = QStackedWidget()
        side.addWidget(self.stack, 1)
        plan = QWidget()
        self.stack.addWidget(plan)
        layout = QVBoxLayout(plan)
        tools = QVBoxLayout()
        tools_top = QHBoxLayout()
        tools_bottom = QHBoxLayout()
        self.button('Pan map', lambda: self.set_tool('pan'), tools_top)
        self.button('Add waypoints', lambda: self.set_tool('waypoints'), tools_top)
        self.button('Undo', self.undo, tools_top)
        self.button('Draw boundary', lambda: self.set_tool('boundary'), tools_bottom)
        self.button('Import KML', self.import_kml, tools_bottom)
        tools.addLayout(tools_top)
        tools.addLayout(tools_bottom)
        layout.addLayout(tools)
        form = QFormLayout()
        self.spacing = self.spin(10, 1, 1000)
        self.margin = self.spin(0, 0, 1000)
        self.angle = self.spin(0, -180, 180)
        self.takeoff = self.spin(3, 0.1, 1000)
        self.survey = self.spin(3, 0.1, 1000)
        self.speed = self.spin(5, 0.1, 20)
        self.takeoff.valueChanged.connect(self.plan_changed)
        self.survey.valueChanged.connect(self.plan_changed)
        self.speed.valueChanged.connect(self.render_table)
        for label, control in [('Pass spacing (m)', self.spacing), ('Margin (m)', self.margin),
                               ('Sweep angle (°)', self.angle), ('Takeoff above Home (m)', self.takeoff),
                               ('Survey above terrain (m)', self.survey), ('Mission speed (m/s)', self.speed)]:
            form.addRow(label, control)
        layout.addLayout(form)
        controls = QHBoxLayout()
        self.button('Generate grid', self.grid, controls)
        self.button('Remove selected', self.remove_selected, controls)
        layout.addLayout(controls)
        self.table = QTableWidget(0, 6)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setHorizontalHeaderLabels(['#', 'Command', 'Latitude', 'Longitude', 'Frame', 'Height'])
        self.table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.table, 1)
        files = QVBoxLayout()
        files_top = QHBoxLayout()
        files_bottom = QHBoxLayout()
        self.button('Import .waypoints', self.import_waypoints, files_top)
        self.button('Export .waypoints', self.export_waypoints, files_top)
        self.button('Upload', self.upload, files_bottom)
        self.button('Read from FC', self.pull, files_bottom)
        fc_default_speed = self.button('Set FC default', self.write_speed, files_bottom)
        fc_default_speed.setToolTip('Persistently changes WP_SPD on the flight controller; generated missions carry their own speed.')
        files.addLayout(files_top)
        files.addLayout(files_bottom)
        layout.addLayout(files)
        fly = QWidget()
        self.stack.addWidget(fly)
        fly_layout = QVBoxLayout(fly)
        self.state = QLabel('Waiting for vehicle telemetry')
        self.state.setObjectName('state')
        fly_layout.addWidget(self.state)
        self.eta = QLabel('Survey complete —\nLanded after RTL —')
        self.eta.setObjectName('eta')
        fly_layout.addWidget(self.eta)
        self.progress = QLabel('Waypoint —')
        fly_layout.addWidget(self.progress)
        self.alert = QLabel('')
        self.alert.setWordWrap(True)
        self.alert.setObjectName('alert')
        fly_layout.addWidget(self.alert)
        self.terrain_status = QLabel('Terrain: waiting for flight controller')
        self.terrain_status.setWordWrap(True)
        fly_layout.addWidget(self.terrain_status)
        actions = QVBoxLayout()
        actions_top = QHBoxLayout()
        actions_bottom = QHBoxLayout()
        self.mode_choice = QComboBox()
        self.mode_choice.addItems(['GUIDED', 'AUTO', 'LOITER', 'RTL', 'LAND'])
        self.mode_choice.setCurrentText('AUTO')
        actions_top.addWidget(self.mode_choice, 1)
        self.mode_action = self.button('Set mode', self.apply_selected_mode, actions_top)
        self.mode_choice.currentTextChanged.connect(self.update_flight_actions)
        self.arm_action = self.button('Arm', self.toggle_arm, actions_bottom)
        self.takeoff_action = self.button('Takeoff…', self.guided_takeoff, actions_bottom)
        actions.addLayout(actions_top)
        actions.addLayout(actions_bottom)
        fly_layout.addLayout(actions)
        self.update_flight_actions()
        self.telemetry_details = QLabel('GPS — · Above Home — · Above terrain — · speed — · battery —')
        fly_layout.addWidget(self.telemetry_details)
        self.battery_needed_label = QLabel('Battery needed to finish mission and RTL —')
        fly_layout.addWidget(self.battery_needed_label)
        rescue_actions = QHBoxLayout()
        rescue_button = QPushButton('Search and rescue…')
        rescue_button.clicked.connect(self.rescue.show)
        rescue_actions.addWidget(rescue_button)
        trigger = QPushButton('Trigger survey mark')
        trigger.clicked.connect(lambda: self.rescue.trigger(self.snapshot))
        rescue_actions.addWidget(trigger)
        fly_layout.addLayout(rescue_actions)
        fly_layout.addWidget(QLabel('Events and FC warnings'))
        self.events = QPlainTextEdit()
        self.events.setReadOnly(True)
        fly_layout.addWidget(self.events, 1)
        self.statusBar().showMessage('Select a connection or attach to existing MAVROS')
        self.setStyleSheet('''
            QMainWindow, QWidget { background: #f5f7f6; color: #203848; font: 12pt "Sans"; }
            #brand { font-size: 19pt; font-weight: 800; color: #185f70; }
            #state { font-size: 18pt; font-weight: 700; }
            #eta { font-size: 16pt; line-height: 150%; color: #185f70; padding: 20px; background: #e2efed; }
            #alert { color: #a1261c; font-weight: 700; }
            QPushButton { background: #ffffff; border: 1px solid #bbcbcf; padding: 9px 13px; border-radius: 7px; }
            QPushButton:hover { background: #dceeea; border-color: #21788a; }
            QPushButton:focus { border: 2px solid #21788a; }
            QTableWidget, QLineEdit, QDoubleSpinBox, QSpinBox { background: white; }
        ''')

    def spin(self, value, minimum, maximum):
        control = PasteableDoubleSpinBox()
        control.setRange(minimum, maximum)
        control.setValue(value)
        control.setDecimals(1)
        return control

    def message(self, text):
        self.statusBar().showMessage(text, 12000)
        if hasattr(self, 'events'):
            self.events.appendPlainText(datetime.now().strftime('%H:%M:%S') + '  ' + str(text))

    def fail(self, error):
        QMessageBox.warning(self, 'MavPlanner', str(error))

    def connected_now(self):
        return (self.snapshot.get('connected') and
                time.monotonic() - self.snapshot.get('last_state', 0) <= 3)

    def confirm(self, title, message):
        return QMessageBox.question(self, title,
            f'{message}\nConnection: {self.connection_type} ({self.worker.node.prefix}). Continue?') == QMessageBox.Yes

    def set_tool(self, tool):
        self.map.tool = tool
        if tool == 'boundary' and self.boundary is not None:
            self.boundary = None
            self.map.boundary = []
            self.map.holes = []
        self.message('Drag the map to pan' if tool == 'pan' else
                     'Click the map to add ' + ('boundary points' if tool == 'boundary' else 'waypoints'))

    def undo(self):
        self.message('Undid the last map edit' if self.map.undo() else 'Nothing to undo')

    def follow(self):
        self.map.follow = True
        if self.map.position:
            self.map.center = self.map.position
        self.map.update()

    def connect_dialog(self):
        if self.snapshot.get('armed'):
            self.fail('Disarm the current vehicle before changing connections.')
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('Connect to a vehicle')
        form = QFormLayout(dialog)
        choice = QComboBox()
        choice.addItems(['Attach to MAVROS', 'Physical Drone', 'Start Simulator'])
        namespace = QLineEdit('mavros')
        device = QLineEdit('/dev/ttyACM0')
        serial_choice = QComboBox()
        serial_choice.addItem('Auto', 'auto')
        serial_choice.addItem('Manual device path', 'manual')
        serial_row = QHBoxLayout()
        serial_row.addWidget(serial_choice, 1)
        refresh_serial = QPushButton('Refresh')
        serial_row.addWidget(refresh_serial)
        def refresh_serial_ports():
            selected = serial_choice.currentData()
            while serial_choice.count() > 2:
                serial_choice.removeItem(2)
            for path, label in detected_serial_ports():
                serial_choice.addItem(label, path)
            index = serial_choice.findData(selected)
            serial_choice.setCurrentIndex(index if index >= 0 else 0)
        refresh_serial.clicked.connect(refresh_serial_ports)
        refresh_serial_ports()
        def show_manual_device():
            visible = choice.currentIndex() == 1 and serial_choice.currentData() == 'manual'
            device.setVisible(visible)
            label = form.labelForField(device)
            if label:
                label.setVisible(visible)
        serial_choice.currentIndexChanged.connect(show_manual_device)
        baud = PasteableSpinBox()
        baud.setRange(9600, 921600)
        baud.setValue(57600)
        system = PasteableSpinBox()
        system.setRange(1, 255)
        system.setValue(1)
        form.addRow('Connection', choice)
        form.addRow('MAVROS namespace', namespace)
        form.addRow('Serial device', serial_row)
        form.addRow('Manual path', device)
        form.addRow('Baud rate', baud)
        form.addRow('System ID', system)
        latitude = CoordinateLineEdit('13.05')
        latitude.setMinimumWidth(190)
        latitude.setPlaceholderText('e.g. 13.05000000')
        longitude = CoordinateLineEdit('80.25')
        longitude.setMinimumWidth(190)
        longitude.setPlaceholderText('e.g. 80.25000000')
        altitude = PasteableDoubleSpinBox()
        altitude.setRange(-100, 10000)
        altitude.setDecimals(1)
        altitude.setValue(0)
        heading = PasteableDoubleSpinBox()
        heading.setRange(-360, 360)
        heading.setDecimals(1)
        heading.setValue(0)
        form.addRow('SITL home latitude', latitude)
        form.addRow('SITL home longitude', longitude)
        form.addRow('SITL home altitude AMSL (m)', altitude)
        form.addRow('SITL home heading (° from north)', heading)

        paste_coordinates = QPushButton('Paste coordinates')
        paste_coordinates.setToolTip('Paste latitude and longitude from the clipboard')
        def paste_sitl_coordinates():
            values = re.findall(r'[-+]?\d+(?:\.\d+)?', latitude.clipboard_text())
            if len(values) >= 2:
                latitude.setText(values[0])
                longitude.setText(values[1])
            else:
                QMessageBox.warning(dialog, 'Paste coordinates',
                                    'Copy a latitude, longitude pair such as 12.959571, 80.054060.')
        paste_coordinates.clicked.connect(paste_sitl_coordinates)
        form.addRow('', paste_coordinates)

        sitl_fields = (latitude, longitude, altitude, heading)
        def show_sitl_fields(index):
            visible = index == 2
            for field in sitl_fields:
                field.setVisible(visible)
                label = form.labelForField(field)
                if label:
                    label.setVisible(visible)
            paste_coordinates.setVisible(visible)
            serial_choice.setVisible(index == 1)
            refresh_serial.setVisible(index == 1)
            serial_label = form.labelForField(serial_row)
            if serial_label:
                serial_label.setVisible(index == 1)
            show_manual_device()
        choice.currentIndexChanged.connect(show_sitl_fields)
        show_sitl_fields(choice.currentIndex())
        accept = QPushButton('Connect')
        def accept_connection():
            if choice.currentIndex() == 1 and serial_choice.currentData() == 'auto':
                if auto_serial_device(detected_serial_ports()) is None:
                    QMessageBox.warning(dialog, 'Serial device',
                        'Auto needs exactly one connected USB serial device. Select a device or enter a manual path.')
                    return
            if choice.currentIndex() == 2:
                try:
                    lat = float(latitude.text().strip())
                    lon = float(longitude.text().strip())
                except ValueError:
                    QMessageBox.warning(dialog, 'SITL home position',
                                        'Enter numeric latitude and longitude.')
                    return
                if (not isfinite(lat) or not isfinite(lon) or
                        not -85 <= lat <= 85 or not -180 <= lon <= 180):
                    QMessageBox.warning(dialog, 'SITL home position',
                                        'Latitude must be -85 to 85; longitude must be -180 to 180.')
                    return
            dialog.accept()
        accept.clicked.connect(accept_connection)
        form.addRow(accept)
        if dialog.exec_():
            selected = choice.currentIndex()
            target = namespace.text().strip() or ('mavplanner_sitl/mavros' if selected == 2 else 'mavros')
            if selected == 2:
                target = 'mavplanner_sitl/mavros'
            try:
                if '/' + target.strip('/') in self.rescue.connections:
                    raise ValueError('The survey drone must use a different MAVROS namespace from the response drones.')
                if selected == 2:
                    try:
                        sitl_latitude = float(latitude.text().strip())
                        sitl_longitude = float(longitude.text().strip())
                    except ValueError as error:
                        raise ValueError('Enter numeric SITL home latitude and longitude.') from error
                    if (not isfinite(sitl_latitude) or not isfinite(sitl_longitude) or
                            not -85 <= sitl_latitude <= 85 or not -180 <= sitl_longitude <= 180):
                        raise ValueError('SITL latitude must be between -85 and 85; longitude between -180 and 180.')
                if selected in (1, 2):
                    executables = subprocess.run(
                        ['ros2', 'pkg', 'executables', 'mavros_extras'],
                        capture_output=True, text=True, timeout=5, check=True).stdout
                    if 'mavros_extras terrain_server' not in executables:
                        raise RuntimeError('MAVROS terrain server is unavailable. Start MavPlanner with '
                                           'mavplanner/launch_desktop.sh after installing the terrain overlay.')
                self.stop_owned()
                if selected == 1:
                    selected_device = serial_choice.currentData()
                    if selected_device == 'auto':
                        selected_device = auto_serial_device(detected_serial_ports())
                    elif selected_device == 'manual':
                        selected_device = device.text().strip()
                    if not selected_device:
                        raise ValueError('Select a serial device or enter a manual path.')
                    command = ['ros2', 'launch', 'mavros', 'apm.launch',
                               'namespace:=' + target, 'fcu_url:=' + selected_device + ':' + str(baud.value()),
                               'tgt_system:=' + str(system.value())]
                    self.owned.append(subprocess.Popen(command, start_new_session=True))
                elif selected == 2:
                    self.sim_dir = tempfile.TemporaryDirectory(prefix='mavplanner-sitl-')
                    ardupilot_root = Path(os.environ.get('MAVPLANNER_ARDUPILOT_DIR',
                                                         str(Path.home() / 'ardupilot')))
                    sim_vehicle = ardupilot_root / 'Tools' / 'autotest' / 'sim_vehicle.py'
                    if not sim_vehicle.is_file():
                        raise RuntimeError('ArduPilot SITL not found. Set MAVPLANNER_ARDUPILOT_DIR '
                                           'to the ArduPilot checkout.')
                    # Keep MAVProxy's console/map visible, and forward its output to
                    # the MAVROS UDP endpoint. MavPlanner still talks to the vehicle
                    # through MAVROS only; no direct MAVLink client is opened here.
                    mavros_port = os.environ.get('MAVPLANNER_SITL_MAVROS_PORT', '14551')
                    command = [sys.executable, str(sim_vehicle),
                               '-v', 'ArduCopter', '-f', 'quad', '-I', '1', '--no-rebuild',
                               '--map', '--console', '--out=udp:127.0.0.1:' + mavros_port,
                               '--use-dir', self.sim_dir.name,
                               '--custom-location',
                               f'{sitl_latitude},{sitl_longitude},{altitude.value()},{heading.value()}']
                    self.owned.append(subprocess.Popen(command, cwd=str(ardupilot_root), start_new_session=True))
                    self.owned.append(subprocess.Popen(['ros2', 'launch', 'mavros', 'apm.launch',
                        'namespace:=' + target,
                        'fcu_url:=udp://:' + mavros_port + '@127.0.0.1:' + mavros_port],
                        start_new_session=True))
                if selected in (1, 2):
                    terrain_prefix = '/' + target.strip('/')
                    terrain_command = ['ros2', 'run', 'mavros_extras', 'terrain_server',
                                       '--ros-args', '-p', 'auto_download:=true']
                    for suffix in ('request', 'data', 'check'):
                        terrain_command += ['-r', f'mavros/terrain/{suffix}:='
                                            f'{terrain_prefix}/terrain/{suffix}']
                    self.owned.append(subprocess.Popen(terrain_command, start_new_session=True))
                self.worker.close()
                self.worker = RosWorker(target, self.bridge.telemetry.emit)
                self.snapshot = {}
                self.connection_type = ('External MAVROS', 'Physical Drone', 'SITL')[selected]
                self.last_warning = ''
                self.last_flight_state = None
                self.fc_params.clear()
                self.params_requested = False
                self.telemetry_requested = False
                self.map.track.clear()
                self.map.position = None
            except Exception as error:
                self.fail(error)
                return
            self.message('Attached to ' + self.worker.node.prefix)

    def stop_owned(self):
        for process in reversed(self.owned):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, 15)
                    process.wait(timeout=5)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    if process.poll() is None:
                        os.killpg(process.pid, 9)
                        process.wait(timeout=5)
        self.owned.clear()
        if self.sim_dir:
            self.sim_dir.cleanup()
            self.sim_dir = None

    def disconnect(self):
        if self.snapshot.get('armed'):
            self.fail('Disarm the current vehicle before disconnecting.')
            return
        self.worker.close()
        self.stop_owned()
        self.worker = RosWorker('mavplanner_disconnected', self.bridge.telemetry.emit)
        self.snapshot = {}
        self.connection_type = 'Disconnected'
        self.last_warning = ''
        self.last_flight_state = None
        self.fc_params.clear()
        self.params_requested = False
        self.telemetry_requested = False
        self.map.position = None
        self.map.track.clear()
        self.connection.setText('Disconnected')
        self.message('Disconnected from vehicle')

    def plan_changed(self):
        self.imported_rows = None
        self.imported_mission = None
        self.speed.setEnabled(True)
        self.speed.setToolTip('Included in generated missions as a speed command.')
        self.render_table()

    def manual_plan_changed(self):
        self.grid_generated = False
        self.route_home = None
        self.plan_changed()

    def render_table(self):
        try:
            mission = self.imported_mission or build_mission(
                self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value())
        except ValueError:
            mission = []
        self.table.setRowCount(len(mission))
        labels = {22: 'TAKEOFF', 16: 'WAYPOINT', 20: 'RTL', CHANGE_SPEED: 'SPEED'}
        for index, item in enumerate(mission):
            command = (f'SPEED {item.params[1]:.1f} m/s' if item.command == CHANGE_SPEED else
                       labels.get(item.command, str(item.command)))
            values = (index + 1, command,
                      f'{item.point.lat:.7f}' if item.command == 16 else '—',
                      f'{item.point.lon:.7f}' if item.command == 16 else '—',
                      'Home' if item.frame == 3 else 'Terrain' if item.frame == 10 else 'Global',
                      f'{item.height:.1f} m' if item.command != 20 else '—')
            for col, value in enumerate(values):
                self.table.setItem(index, col, QTableWidgetItem(str(value)))

    def grid(self):
        try:
            boundary = self.boundary or Boundary(tuple(self.map.boundary))
            self.map.record_state()
            home = self.route_reference(self.snapshot)
            self.map.points = generate_grid(boundary, self.spacing.value(), self.margin.value(),
                                            self.angle.value(), home)
            self.plan_changed()
            self.grid_generated = True
            self.route_home = home
            self.map.update()
            self.message(f'Generated {len(self.map.points)} route points')
        except Exception as error:
            self.fail(error)

    def route_reference(self, data):
        if data.get('armed'):
            return data.get('home')
        if time.monotonic() - data.get('last_fix', 0) <= 3:
            return data.get('position')
        return data.get('home')

    def update_grid_start(self, data):
        if not self.grid_generated or self.upload_pending or data.get('armed'):
            return
        home = self.route_reference(data)
        if home is None or (self.route_home is not None and distance(home, self.route_home) < 2):
            return
        boundary = self.boundary or Boundary(tuple(self.map.boundary))
        route = generate_grid(boundary, self.spacing.value(), self.margin.value(),
                              self.angle.value(), home)
        self.route_home = home
        if route != self.map.points:
            self.map.record_state()
            self.map.points = route
            self.render_table()
            self.map.update()
            self.message('Survey start updated for current aircraft position')

    def import_kml(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Import KML', '', 'KML (*.kml)')
        if path:
            try:
                self.map.record_state()
                self.boundary = parse_kml(path)
                self.map.boundary = list(self.boundary.outer)
                self.map.holes = [list(hole) for hole in self.boundary.holes]
                self.map.center = self.boundary.outer[0]
                self.map.update()
            except Exception as error:
                self.fail(error)

    def remove_selected(self):
        row = self.table.currentRow()
        try:
            mission = self.imported_mission or build_mission(
                self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value())
        except ValueError:
            return
        if not 0 <= row < len(mission) or mission[row].command != 16:
            return
        index = sum(item.command == 16 for item in mission[:row])
        if 0 <= index < len(self.map.points):
            self.map.record_state()
            self.map.points.pop(index)
            self.manual_plan_changed()
            self.map.update()

    def import_waypoints(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Import mission', '', 'Waypoints (*.waypoints)')
        if path:
            try:
                rows = read_waypoints(path)
                _, mission = split_home(rows)
                self.map.record_state()
                self.imported_rows = list(rows)
                self.imported_mission = list(mission)
                self.grid_generated = False
                self.speed.setEnabled(False)
                self.speed.setToolTip('Imported missions retain the speed commands in the file.')
                self.map.points = [item.point for item in mission if item.command == 16]
                self.render_table()
                self.map.update()
                self.message(f'Imported {len(mission)} mission items')
            except Exception as error:
                self.fail(error)

    def export_waypoints(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Export mission', '', 'Waypoints (*.waypoints)')
        if path:
            try:
                mission = self.imported_rows or build_mission(
                    self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value())
                write_waypoints(path, mission)
                self.message('Mission exported')
            except Exception as error:
                self.fail(error)

    def pull(self):
        self.worker.node.pull(lambda result, error: self.bridge.result.emit(error or
            (f'Read {result.wp_received} items from FC' if result.success else 'FC mission read failed')))

    def upload(self):
        data = self.snapshot
        self.update_grid_start(data)
        if not self.connected_now() or data.get('armed') or time.monotonic()-data.get('last_fix', 0)>3:
            self.fail('Connect a disarmed vehicle with current GPS and telemetry before uploading.')
            return
        if data.get('fix_type') is None or data['fix_type'] < 3:
            self.fail('Wait for a confirmed 3D GPS fix from MAVROS before uploading.')
            return
        if self.upload_pending:
            self.fail('Mission transfer is already in progress.')
            return
        if not data.get('home'):
            self.fail('Wait for the flight controller Home position before uploading.')
            return
        try:
            items = self.imported_mission or build_mission(
                self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value())
        except Exception as error:
            self.fail(error)
            return
        speed_item = next((item for item in items if item.command == CHANGE_SPEED), None)
        speed_text = (f'\nMission speed: {speed_item.params[1]:.1f} m/s.' if speed_item else
                      '\nThis mission has no speed command; the FC default will apply.')
        if not self.confirm('Upload mission',
                            f'Upload {len(items)} mission items to the flight controller?' + speed_text):
            return
        self.upload_pending = True
        self.upload_version = self.worker.node.data['mission_version']
        self.message('Uploading mission')
        rows = controller_rows(items, data['home'])
        self.worker.node.push(rows, lambda result, error: self._uploaded(items, len(rows), result, error))

    def _uploaded(self, items, count, result, error):
        if error or not result or not result.success or result.wp_transfered != count:
            self.upload_pending = False
            self.bridge.result.emit(error or 'Mission transfer was incomplete')
            return
        self.upload_version = self.worker.node.data['mission_version']
        self.worker.node.pull(lambda pulled, problem: self._verified(items, pulled, problem))

    def _verified(self, items, result, error):
        if error or not result or not result.success:
            self.upload_pending = False
            self.bridge.result.emit(error or 'Mission readback failed')
            return
        self.bridge.verify.emit(items, self.upload_version)

    def _verify_ui(self, items, previous_version):
        deadline = time.monotonic() + 5

        def check():
            snapshot = self.worker.node.data
            actual = snapshot.get('mission', [])
            if snapshot['mission_version'] <= previous_version and time.monotonic() < deadline:
                QTimer.singleShot(300, check)
                return
            mismatch = (compare(items, actual) if snapshot['mission_version'] > previous_version
                        else 'No fresh mission list arrived after FC readback.')
            self.upload_pending = False
            self.uploaded = mismatch is None
            self.message('Mission uploaded and verified' if mismatch is None else mismatch)

        check()

    def write_speed(self):
        if not self.connected_now() or self.snapshot.get('armed') or 'WP_SPD' not in self.fc_params:
            self.fail('Wait for the FC parameters on a connected, disarmed vehicle before writing speed.')
            return
        value = self.speed.value()
        if not self.confirm('Change waypoint speed', f'Write WP_SPD = {value:.1f} m/s to the flight controller?'):
            return
        self.worker.node.set_param('WP_SPD', value, False, lambda result, error:
            self._parameter_written('WP_SPD', value, result, error))

    def update_flight_actions(self):
        mode = self.mode_choice.currentText()
        armed = bool(self.snapshot.get('armed'))
        self.mode_action.setText('Start mission' if mode == 'AUTO' and armed else
                                 'Prepare mission' if mode == 'AUTO' else 'Set ' + mode)
        self.arm_action.setText('Disarm' if armed else 'Arm')
        self.takeoff_action.setVisible(mode == 'GUIDED')
        self.takeoff_action.setEnabled(armed and self.snapshot.get('mode') == 'GUIDED')

    def apply_selected_mode(self):
        mode = self.mode_choice.currentText()
        if mode == 'AUTO':
            if self.snapshot.get('armed'):
                self.start_auto()
            else:
                self.prepare_auto()
        else:
            self.set_mode(mode)

    def toggle_arm(self):
        self.set_arm(not bool(self.snapshot.get('armed')))

    def prepare_auto(self):
        if not self.connected_now() or self.snapshot.get('armed'):
            self.fail('Connect a disarmed vehicle before preparing the mission.')
            return
        if not self.snapshot.get('mission'):
            self.fail('Upload or read a mission before preparing AUTO.')
            return
        self.worker.node.get_param('AUTO_OPTIONS', lambda result, error:
                                   self.bridge.auto_options.emit(result, error))

    def _parameter_written(self, name, expected, result, error):
        if error or not result or not result.success:
            self.bridge.result.emit(error or name + ' write failed')
            return
        self.worker.node.get_param(name, lambda read, problem:
            self._parameter_readback(name, expected, read, problem))

    def _parameter_readback(self, name, expected, result, error):
        if error or not result or len(result.values) != 1:
            self.bridge.result.emit(error or name + ' readback failed')
            return
        value = result.values[0]
        actual = value.integer_value if name == 'AUTO_OPTIONS' else value.double_value
        if abs(actual - expected) < 0.01:
            self.fc_params[name] = actual
            self.bridge.result.emit(name + ' verified')
        else:
            self.bridge.result.emit(name + ' readback mismatch')

    def set_mode(self, mode):
        if not self.connected_now():
            self.fail('Connect to a vehicle before changing flight mode.')
            return
        if mode in ('GUIDED', 'RTL', 'LAND') and not self.confirm(mode, f'Switch the aircraft to {mode}?'):
            return
        self.pending_command = ('mode', mode, time.monotonic() + 8)
        self.worker.node.mode(mode, lambda result, error: self._command_result(
            'mode', mode, bool(result and result.mode_sent), error))

    def guided_takeoff(self):
        if not self.connected_now():
            self.fail('Connect to a vehicle before guided takeoff.')
            return
        if not self.snapshot.get('armed'):
            self.fail('Arm the vehicle before guided takeoff.')
            return
        altitude, accepted = QInputDialog.getDouble(
            self, 'Guided takeoff', 'Takeoff altitude above home (m):',
            max(1.0, self.takeoff.value()), 0.1, 1000.0, 1)
        if not accepted:
            return
        if not self.confirm('Guided takeoff', f'Climb to {altitude:.1f} m above home?'):
            return

        def mode_result(result, error):
            if error or not result or not result.mode_sent:
                self.fail(error or 'Flight controller rejected GUIDED mode.')
                return
            self.worker.node.takeoff(altitude, lambda response, problem: self._command_result(
                'takeoff', f'{altitude:.1f} m', bool(response and response.success), problem))

        self.worker.node.mode('GUIDED', mode_result)

    def _command_result(self, kind, expected, accepted, error):
        if not accepted or error:
            self.pending_command = None
            self.bridge.result.emit(error or f'{expected} rejected by flight controller')
        else:
            self.bridge.result.emit(f'{expected} accepted; waiting for vehicle state')

    def set_arm(self, armed):
        if not self.connected_now():
            self.fail('Connect to a vehicle before arming or disarming.')
            return
        if not armed and self.snapshot.get('landed') != 1:
            self.fail('Ground disarm requires landed telemetry.')
            return
        if armed and not self.confirm('Arm aircraft', 'Arm the aircraft?'):
            return
        self.pending_command = ('armed', armed, time.monotonic() + 8)
        self.worker.node.arm(armed, lambda result, error: self._command_result(
            'armed', armed, bool(result and result.success), error))

    def start_auto(self):
        if not self.connected_now() or not self.snapshot.get('armed'):
            self.fail('Connect and arm the vehicle before starting AUTO.')
            return
        mission = self.snapshot.get('mission') or []
        if not mission:
            self.fail('Read or upload a mission before starting AUTO.')
            return
        if self.grid_generated and self.snapshot.get('home'):
            boundary = self.boundary or Boundary(tuple(self.map.boundary))
            route = generate_grid(boundary, self.spacing.value(), self.margin.value(),
                                  self.angle.value(), self.snapshot['home'])
            uploaded_points = [item.point for item in mission if item.command == 16]
            if uploaded_points and distance(route[0], uploaded_points[0]) > 0.5:
                self.fail('Arming Home changed the nearest survey start. Disarm, reupload the '
                          'updated route, and then start AUTO.')
                return
        if (time.monotonic() - self.snapshot.get('last_fix', 0) > 3 or
                (self.snapshot.get('fix_type') or 0) < 3 or not self.snapshot.get('home')):
            self.fail('Wait for current GPS, a confirmed 3D fix, and FC Home before starting AUTO.')
            return
        if any(item.frame in (10, 11) for item in mission):
            pending = self.snapshot.get('terrain_pending')
            if pending is None or pending > 0:
                self.fail('Terrain mission is not ready: wait for an FC terrain report with zero pending blocks. '
                          'The FC needs terrain data for the flight area.')
                return
        # Ground AUTO takeoff needs either pilot throttle or AUTO_OPTIONS bit 1.
        # The desktop/SITL path has no throttle control, so never silently enter
        # an AUTO state that will wait until ArduPilot disarms on the ground.
        if self.snapshot.get('landed') == 1:
            self.worker.node.get_param('AUTO_OPTIONS', lambda result, error:
                                       self.bridge.auto_options.emit(result, error))
            return
        self._confirm_start_auto()

    def _start_auto_option_read(self, result, error):
        if error or not result or len(result.values) != 1 or result.values[0].type != 2:
            self.bridge.result.emit(error or 'Cannot verify AUTO_OPTIONS; AUTO takeoff was not started.')
            return
        options = result.values[0].integer_value
        self.fc_params['AUTO_OPTIONS'] = options
        if not options & 2:
            if self.snapshot.get('armed'):
                self.message('AUTO needs takeoff preparation. Disarm, select AUTO, then press Prepare mission.')
                return
            if not self.confirm('Prepare AUTO', 'Enable takeoff without raising transmitter throttle?'):
                return
            value = options | 2
            self.worker.node.set_param('AUTO_OPTIONS', value, True, lambda written, problem:
                                       self._parameter_written('AUTO_OPTIONS', value, written, problem))
            return
        if not self.snapshot.get('armed'):
            self.message('AUTO takeoff ready. Arm the aircraft, then press Start mission.')
            return
        if not self.connected_now() or not self.snapshot.get('armed'):
            self.bridge.result.emit('Vehicle disarmed or disconnected before AUTO could start.')
            return
        self._confirm_start_auto()

    def _confirm_start_auto(self):
        choice = QMessageBox.question(self, 'Start AUTO',
            'Selected vehicle: ' + self.worker.node.prefix +
            '\nEntering AUTO may start takeoff immediately. Continue?')
        if choice == QMessageBox.Yes:
            self.set_mode('AUTO')

    def telemetry(self, data):
        self.snapshot = data
        armed = bool(data.get('armed'))
        if armed and not self.last_battery_armed:
            self.battery_samples.clear()
        self.last_battery_armed = armed
        battery = data.get('battery')
        now = time.monotonic()
        if (armed and battery is not None and isfinite(battery) and 0 <= battery <= 1 and
                (not self.battery_samples or now - self.battery_samples[-1][0] >= 5)):
            self.battery_samples.append((now, battery))
        while self.battery_samples and now - self.battery_samples[0][0] > 300:
            self.battery_samples.popleft()
        self.update_grid_start(data)
        self.map.set_vehicle(data)
        if data.get('connected') and not self.telemetry_requested:
            self.telemetry_requested = True
            self.worker.node.start_telemetry(lambda result, error: self.bridge.result.emit(
                error or ('MAVROS telemetry active' if result and result.success else
                          'MAVROS extended-state stream was rejected')))
        if not data.get('connected'):
            self.telemetry_requested = False
        mission = data.get('mission') or []
        self.map.mission_points = [item.point for item in mission if item.command == 16]
        self.map.mission_point_sequences = [index for index, item in enumerate(mission)
                                            if item.command == 16]
        if data.get('connected') and (not self.params_requested or
                                      time.monotonic() - self.last_param_request > 8):
            self.params_requested = True
            self.last_param_request = time.monotonic()
            for name in ('WP_SPD', 'WP_SPD_UP', 'RTL_ALT_M', 'RTL_SPEED_MS',
                         'RTL_LOIT_TIME', 'LAND_SPD_MS', 'RTL_ALT_FINAL_M', 'AUTO_OPTIONS'):
                self.worker.node.get_param(name, lambda result, error, name=name:
                    self._remember_param(name, result, error))
        if not data.get('connected'):
            self.params_requested = False
        connected = data.get('connected')
        live = self.connected_now()
        self.connection.setText(f'{self.connection_type} · {self.worker.node.prefix} · ' +
                                ('connected' if live else 'telemetry stale' if connected else 'disconnected'))
        landed = {1: 'Landed', 2: 'In flight', 3: 'Taking off', 4: 'Landing'}.get(data.get('landed'), 'Flight state —')
        self.state.setText(f"{data.get('mode') or 'No mode'} · {'Armed' if data.get('armed') else 'Disarmed'} · {landed}")
        self.progress.setText('Active mission item ' + str(data.get('sequence', 0)))
        status = data.get('message', '')
        if status and status != self.last_warning:
            self.last_warning = status
            self.message('FC: ' + status)
        flight_state = (data.get('mode'), data.get('armed'), data.get('landed'))
        if data.get('connected') and flight_state != self.last_flight_state:
            self.last_flight_state = flight_state
            self.message(f'FC state: {flight_state[0]} · ' +
                         ('armed' if flight_state[1] else 'disarmed') +
                         f' · landed state {flight_state[2]}')
        self.update_vehicle_alerts()
        if self.pending_command and data.get(self.pending_command[0]) == self.pending_command[1]:
            self.message('Vehicle confirmed ' + str(self.pending_command[1]))
            self.pending_command = None
        battery = data.get('battery')
        battery_text = f'{battery * 100:.0f}%' if battery is not None and isfinite(battery) and battery >= 0 else '—'
        voltage = data.get('battery_voltage')
        current = data.get('battery_current')
        voltage_text = f'{voltage:.1f} V' if voltage is not None else '—'
        current_text = f'{current:.1f} A' if current is not None else '—'
        position = data.get('position')
        position_text = f'{position.lat:.6f}, {position.lon:.6f}' if position else '—'
        altitude = data.get('altitude')
        above_terrain = terrain_altitude(data.get('terrain_height'),
                                          data.get('last_terrain_report', 0), time.monotonic())
        speed = data.get('speed')
        self.telemetry_details.setText(
            f"GPS fix {data.get('fix_type') if data.get('fix_type') is not None else 'unknown'} · "
            f"satellites {data.get('satellites') if data.get('satellites') is not None else 'unknown'} · {position_text}\n"
            f"Above Home {f'{altitude:.1f} m' if altitude is not None else '—'} · "
            f"Above terrain {f'{above_terrain:.1f} m' if above_terrain is not None else '—'} · "
            f"speed {f'{speed:.1f} m/s' if speed is not None else '—'} · "
            f"battery {battery_text} · {voltage_text} · {current_text}")

    def update_vehicle_alerts(self):
        if not self.connected_now():
            self.terrain_status.setText('Terrain: waiting for flight controller')
            self.alert.clear()
            return
        data = self.snapshot
        pending = data.get('terrain_pending')
        warning = data.get('message', '')
        waiting_warning = warning.lower().strip() == 'prearm: waiting for terrain data'
        terrain_report_time = data.get('last_terrain_report', 0)
        if waiting_warning and pending == 0 and terrain_report_time > data.get('last_warning_time', 0):
            warning = ''
        self.alert.setText(warning)
        if pending is None or (waiting_warning and warning and pending == 0):
            terrain_status = 'Waiting for a terrain report'
        elif pending > 0:
            terrain_status = f'{pending} blocks pending'
        else:
            terrain_status = 'No blocks pending'
        self.terrain_status.setText(f'Terrain: {terrain_status}')

    def _remember_param(self, name, result, error):
        if error or not result or len(result.values) != 1:
            return
        value = result.values[0]
        if value.type == 2:
            self.fc_params[name] = value.integer_value
        elif value.type == 3:
            self.fc_params[name] = value.double_value

    def refresh(self):
        data = self.snapshot
        self.battery_needed_label.setText('Battery needed to finish mission and RTL —')
        self.update_vehicle_alerts()
        self.update_flight_actions()
        if self.pending_command and time.monotonic() > self.pending_command[2]:
            self.message('Vehicle did not confirm ' + str(self.pending_command[1]))
            self.pending_command = None
        stale = time.monotonic() - data.get('last_fix', 0) > 3
        if stale and data.get('position'):
            self.connection.setText(f'{self.connection_type} · {self.worker.node.prefix} · GPS stale')
        if not self.connected_now() or stale:
            planned = survey_duration(self.map.points, self.speed.value(), data.get('home'))
            survey_text = f'~{int(planned//60)}m {int(planned%60)}s' if planned is not None else '—'
            self.eta.setText('Survey complete ' + survey_text + '\nLanded after RTL —')
            return
        mission = data.get('mission') or []
        _, body = split_home(mission)
        sequence = data.get('sequence', 0)
        points = [item.point for index, item in enumerate(mission)
                  if index >= sequence and item.command == 16]
        if not mission and not points:
            points = self.map.points
        start = data.get('position')
        speed = next((item.params[1] for item in body if item.command == CHANGE_SPEED),
                     self.fc_params.get('WP_SPD', self.speed.value()))
        if data.get('mode') == 'AUTO' and data.get('speed', 0) > 0.5:
            speed = min(speed, max(0.5, data['speed']))
        survey, total, hover = estimate(
            start, points, data.get('home'), speed, data.get('altitude'),
            self.fc_params.get('WP_SPD_UP'), self.fc_params.get('RTL_ALT_M'),
            self.fc_params.get('RTL_SPEED_MS'),
            self.fc_params.get('RTL_LOIT_TIME', 0) / 1000,
            self.fc_params.get('LAND_SPD_MS'), self.fc_params.get('RTL_ALT_FINAL_M'))
        needed = battery_needed(total, data.get('battery'), data.get('battery_current'),
                                data.get('battery_capacity'), list(self.battery_samples))
        if needed is not None:
            self.battery_needed_label.setText(f'Battery needed to finish mission and RTL ~{needed:.0f}%')
        fmt = lambda seconds: f'{int(seconds//60)}m {int(seconds%60)}s'
        if data.get('landed') == 1 and not data.get('armed') and mission:
            self.eta.setText('Mission stopped · landed' if sequence < len(mission) - 1
                             else 'Mission ended · landed')
            return
        survey_text = '—' if survey is None else '~' + fmt(survey)
        if hover:
            landing_text = 'RTL ends in hover'
        elif total is None:
            landing_text = '—'
        else:
            landing_text = '~' + fmt(total)
        if data.get('mode') not in ('AUTO', 'RTL') and data.get('armed'):
            survey_text += ' · paused'
            landing_text += ' · paused'
        self.eta.setText('Survey complete ' + survey_text + '\nLanded after RTL ' + landing_text)

    def closeEvent(self, event):
        self.rescue.set_connections({})
        self.worker.close()
        self.stop_owned()
        super().closeEvent(event)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--attach', default='mavros')
    args, _ = parser.parse_known_args()
    app = QApplication(sys.argv[:1])
    window = Window(args.attach)
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
