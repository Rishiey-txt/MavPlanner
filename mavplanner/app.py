"""Desktop entry point for MavPlanner."""
import argparse
import gzip
import signal
import sys
import threading
import time
import os
import subprocess
import tempfile
import re
import urllib.request
from collections import deque
from datetime import datetime
from pathlib import Path
from math import floor, isfinite

from PyQt5.QtCore import QEvent, QObject, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QClipboard, QImage, QKeySequence, QPixmap
from PyQt5.QtWidgets import (
    QAbstractItemView, QApplication, QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QFormLayout,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QPlainTextEdit, QShortcut, QSpinBox, QStackedWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
    QInputDialog,
)

from .map import MapCanvas, TILE_URLS
from .eta import estimate
from .mission import Boundary, Point, CHANGE_SPEED, build_mission, compare, controller_rows, generate_grid, parse_kml, read_waypoints, split_home, survey_duration, write_waypoints
from .flight_data import auto_serial_device, battery_needed, detected_serial_ports, terrain_altitude
from .ros import RosWorker
from .widgets import CoordinateLineEdit, PasteableDoubleSpinBox, PasteableSpinBox
from .connection import (CONNECTION_NAMES, SITL, ConnectionDialog, check_terrain_server,
                         launch_connection, stop_processes, target_namespace)
from .swarm import Settings, Slave, Swarm


STALE_TIMEOUT = 6


class Bridge(QObject):
    telemetry = pyqtSignal(dict)
    result = pyqtSignal(str)
    verify = pyqtSignal(object, int)
    auto_options = pyqtSignal(object, object)
    auto_option_written = pyqtSignal(object, object)
    fleet = pyqtSignal(int, dict)
    video_frame = pyqtSignal(QImage)
    video_status = pyqtSignal(str)
    ml_detection = pyqtSignal(float, float, object)


class FleetDrone:
    """One added drone: its own MAVROS node, optional launched processes, and slave logic."""
    def __init__(self, drone_id, name, role, worker, owned, sim_dir, connection_type, slave=None,
                 system_id=1, is_sitl=False):
        self.id = drone_id
        self.name = name
        self.role = role
        self.worker = worker
        self.owned = owned
        self.sim_dir = sim_dir
        self.connection_type = connection_type
        self.slave = slave
        self.system_id = system_id
        self.is_sitl = is_sitl
        self.snapshot = {}
        self.telemetry_requested = False
        self.last_telemetry_request_at = 0.0
        self.last_warning = ''

    def live(self):
        return bool(self.snapshot.get('connected')) and time.monotonic() - self.snapshot.get('last_state', 0) <= STALE_TIMEOUT

    def close(self):
        self.worker.close()
        stop_processes(self.owned)
        if self.sim_dir:
            self.sim_dir.cleanup()
            self.sim_dir = None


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
        self.bridge.auto_option_written.connect(self._auto_option_written)
        self.bridge.fleet.connect(self.fleet_telemetry)
        self.bridge.video_frame.connect(self._on_video_frame)
        self.bridge.video_status.connect(self._on_video_status)
        self.bridge.ml_detection.connect(self.on_ml_human_detected)
        self._video_stop = None
        self._video_thread = None
        self._detected_target = None
        self._last_auto_trigger_at = 0.0
        self._initial_namespace = namespace
        self._worker_token = 1
        self.worker = RosWorker(namespace or 'mavros', self._telemetry_callback(self._worker_token))
        self.settings = Settings()
        self.swarm = Swarm(self.settings, say=self.message)
        self.fleet = {}
        self.fleet_next = 1
        self.snapshot = {}
        self.fc_params = {}
        self.params_requested = False
        self.telemetry_requested = False
        self._last_telemetry_request_at = 0.0
        self._last_connection_values = None
        self.last_param_request = 0
        self.boundary = None
        self.imported_mission = None
        self.imported_rows = None
        self.uploaded = False
        self.upload_pending = False
        self.upload_version = None
        self.battery_samples = deque(maxlen=300)
        self.last_battery_armed = False
        self.auto_option_write_pending = False
        self.owned = []
        self.connection_type = 'External MAVROS'
        self.system_id = 1
        self.is_sitl = False
        self.pending_command = None
        self.last_warning = ''
        self.last_flight_state = None
        self._last_flight_actions = None
        self._last_telemetry_details_at = 0.0
        self._last_mission_version = None
        self._last_fleet_rows = None
        self._last_trigger_rows = None
        self.sim_dir = None
        self.build_ui()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)
        self.fleet_timer = QTimer(self)
        self.fleet_timer.timeout.connect(self.fleet_tick)
        self.fleet_timer.start(500)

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
        reconnect_btn = self.button('Reconnect', self.reconnect, header)
        reconnect_btn.setToolTip('Reconnect to the vehicle without restarting MavPlanner.')
        self.button('Disconnect', self.disconnect, header)
        new_btn = self.button('New window', self.new_window, header)
        new_btn.setToolTip('Reset map, mission, fleet, and connection as freshly launched.')
        column.addLayout(header)
        row = QHBoxLayout()
        column.addLayout(row, 1)
        map_panel = QWidget()
        map_layout = QHBoxLayout(map_panel)
        map_layout.setContentsMargins(0, 0, 0, 0)
        self.map = MapCanvas()
        self.map.on_edit = self.plan_changed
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
        self.button('Swarm', lambda: select_view(2), tabs)
        self.button('Video feed', lambda: select_view(3), tabs)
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
        self.altitude_mode = QComboBox()
        self.altitude_mode.addItems(['Terrain', 'Relative'])
        self.altitude_mode.currentTextChanged.connect(self._altitude_mode_changed)
        self.takeoff.valueChanged.connect(self.plan_changed)
        self.survey.valueChanged.connect(self.plan_changed)
        self.speed.valueChanged.connect(self.render_table)
        self.survey_label = QLabel('Survey above terrain (m)')
        for label, control in [('Pass spacing (m)', self.spacing), ('Margin (m)', self.margin),
                               ('Sweep angle (°)', self.angle), ('Takeoff above Home (m)', self.takeoff),
                               ('Altitude mode', self.altitude_mode),
                               (self.survey_label, self.survey), ('Mission speed (m/s)', self.speed)]:
            form.addRow(label, control)
        layout.addLayout(form)
        controls = QHBoxLayout()
        self.button('Generate grid', self.grid, controls)
        self.button('Remove selected', self.remove_selected, controls)
        self.update_terrain_btn = self.button('Update terrain data', self.update_terrain_data, controls)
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
        self.fly_trigger = self.button('Trigger location  (Ctrl+T)', self.trigger_from_master, fly_layout)
        self.fly_trigger.setObjectName('trigger')
        self.fly_trigger.setToolTip('Send a slave drone to the master\'s current position.')
        self.swarm_status = QLabel('No slave drones added (Swarm tab)')
        self.swarm_status.setWordWrap(True)
        fly_layout.addWidget(self.swarm_status)
        self.trigger_shortcut = QShortcut(QKeySequence('Ctrl+T'), self)
        self.trigger_shortcut.activated.connect(self.trigger_from_master)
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
        fly_layout.addWidget(QLabel('Events and FC warnings'))
        self.events = QPlainTextEdit()
        self.events.setReadOnly(True)
        self.events.setMaximumBlockCount(500)
        fly_layout.addWidget(self.events, 1)
        self.build_swarm_page()
        self.build_video_page()
        self.statusBar().showMessage('Select a connection or attach to existing MAVROS')
        self.setStyleSheet('''
            QMainWindow, QWidget { background: #f5f7f6; color: #203848; font: 12pt "Sans"; }
            #brand { font-size: 19pt; font-weight: 800; color: #185f70; }
            #state { font-size: 18pt; font-weight: 700; }
            #eta { font-size: 16pt; line-height: 150%; color: #185f70; padding: 20px; background: #e2efed; }
            #alert { color: #a1261c; font-weight: 700; }
            #trigger { background: #c0392b; color: white; font-weight: 700; font-size: 15pt; padding: 16px; border: 0; }
            #trigger:hover { background: #a93226; }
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
        line = datetime.now().strftime('%H:%M:%S') + '  ' + str(text)
        if hasattr(self, 'events'):
            self.events.appendPlainText(line)
        if hasattr(self, 'swarm_log'):
            self.swarm_log.appendPlainText(line)

    def fail(self, error):
        QMessageBox.warning(self, 'MavPlanner', str(error))

    def _telemetry_callback(self, token):
        return lambda data: self.bridge.telemetry.emit({'_token': token, **data})

    def connected_now(self):
        return (self.snapshot.get('connected') and
                time.monotonic() - self.snapshot.get('last_state', 0) <= STALE_TIMEOUT)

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

    def _set_label(self, label, text):
        if label.text() != text:
            label.setText(text)

    def _connection_text(self):
        data = self.snapshot
        prefix = self.worker.node.prefix
        if not data.get('connected'):
            return f'{self.connection_type} · {prefix} · disconnected'
        if not self.connected_now():
            return f'{self.connection_type} · {prefix} · telemetry stale'
        if data.get('position') and time.monotonic() - data.get('last_fix', 0) > STALE_TIMEOUT:
            return f'{self.connection_type} · {prefix} · GPS stale'
        return f'{self.connection_type} · {prefix} · connected'

    def _reset_vehicle_state(self):
        self.snapshot = {}
        self.last_warning = ''
        self.last_flight_state = None
        self._last_flight_actions = None
        self._last_telemetry_details_at = 0.0
        self._last_mission_version = None
        self.pending_command = None
        self.upload_pending = False
        self.uploaded = False
        self.upload_version = None
        self.auto_option_write_pending = False
        self.battery_samples.clear()
        self.last_battery_armed = False
        self.fc_params.clear()
        self.params_requested = False
        self.telemetry_requested = False
        self._last_telemetry_request_at = 0.0
        self.map.reset_vehicle()

    def _connect_with_values(self, values):
        target = target_namespace(values, instance=1)
        prefix = '/' + target.strip('/')
        if any(d.worker.node.prefix == prefix for d in self.fleet.values()):
            raise ValueError(
                f'{prefix} is already in use by an added drone. Choose a different MAVROS namespace.')
        if values['selected'] == SITL and any(
            d.is_sitl and d.system_id == values['system'] for d in self.fleet.values()
        ):
            raise ValueError(
                f"System ID {values['system']} is already in use by a SITL drone in the Swarm tab.")
        check_terrain_server(values)
        self.worker.close()
        self.stop_owned()
        try:
            target, self.sim_dir = launch_connection(values, self.owned, instance=1)
            self._worker_token += 1
            self.worker = RosWorker(target, self._telemetry_callback(self._worker_token))
            self.connection_type = CONNECTION_NAMES[values['selected']]
            self.system_id = values['system']
            self.is_sitl = values['selected'] == SITL
            self._last_connection_values = dict(values)
            self._reset_vehicle_state()
        except Exception:
            if self.worker.node._closed:
                self._worker_token += 1
                self.worker = RosWorker('mavplanner_disconnected', self._telemetry_callback(self._worker_token))
                self.connection_type = 'Disconnected'
                self.is_sitl = False
                self._reset_vehicle_state()
                self._set_label(self.connection, 'Disconnected')
            raise

    def connect_dialog(self):
        if self.snapshot.get('armed'):
            self.fail('Disarm the current vehicle before changing connections.')
            return
        dialog = ConnectionDialog(self)
        if not dialog.exec_():
            return
        values = dialog.values()
        try:
            self._connect_with_values(values)
        except Exception as error:
            self.fail(error)
            return
        self.message('Attached to ' + self.worker.node.prefix)

    def reconnect(self):
        if self.snapshot.get('armed'):
            self.fail('Disarm the current vehicle before reconnecting.')
            return
        try:
            if self._last_connection_values is not None:
                self._connect_with_values(dict(self._last_connection_values))
            else:
                self.worker.close()
                self.stop_owned()
                self._worker_token += 1
                self.worker = RosWorker(
                    self._initial_namespace or 'mavros',
                    self._telemetry_callback(self._worker_token),
                )
                self.connection_type = 'External MAVROS'
                self.system_id = 1
                self.is_sitl = False
                self._reset_vehicle_state()
                self._set_label(self.connection, 'Connecting to MAVROS')
        except Exception as error:
            self.fail(error)
            return
        self.message('Reconnecting to ' + self.worker.node.prefix)

    def stop_owned(self):
        stop_processes(self.owned)
        if self.sim_dir:
            self.sim_dir.cleanup()
            self.sim_dir = None

    def disconnect(self):
        if self.snapshot.get('armed'):
            self.fail('Disarm the current vehicle before disconnecting.')
            return
        self.worker.close()
        self.stop_owned()
        self._worker_token += 1
        self.worker = RosWorker('mavplanner_disconnected', self._telemetry_callback(self._worker_token))
        self.connection_type = 'Disconnected'
        self.is_sitl = False
        self._reset_vehicle_state()
        self._set_label(self.connection, 'Disconnected')
        self.message('Disconnected from vehicle')

    def new_window(self):
        if self.snapshot.get('armed') or any(d.snapshot.get('armed') for d in self.fleet.values()):
            self.fail('Disarm all vehicles before starting a new window.')
            return
        self.stop_video_feed()
        self._detected_target = None
        self.detected_label.setText('Detected human location: —')
        self.trigger_detected_btn.setEnabled(False)
        self.auto_trigger_check.setChecked(False)
        self.video_display.clear()
        self.video_display.setText('Processed ML video feed\n(No active stream)')
        self._on_video_status('Video feed: idle (Herelink -> ML model -> display)')
        for drone in list(self.fleet.values()):
            drone.close()
        self.fleet.clear()
        self.fleet_next = 1
        self._last_selected_slave_id = None
        self._last_fleet_rows = None
        self._last_trigger_rows = None
        self.settings = Settings()
        self.swarm = Swarm(self.settings, say=self.message)
        self.hover_spin.setValue(self.settings.hover)
        self.altitude_spin.setValue(self.settings.altitude)
        self.speed_spin.setValue(self.settings.speed)
        self.terrain_check.setChecked(self.settings.terrain)
        self.refresh_sources()
        self.worker.close()
        self.stop_owned()
        self._worker_token += 1
        self.worker = RosWorker(self._initial_namespace or 'mavros', self._telemetry_callback(self._worker_token))
        self.connection_type = 'External MAVROS'
        self.system_id = 1
        self.is_sitl = False
        self._last_connection_values = None
        self.boundary = None
        self.imported_mission = None
        self.imported_rows = None
        self.spacing.setValue(10)
        self.margin.setValue(0)
        self.angle.setValue(0)
        self.takeoff.setValue(3)
        self.survey.setValue(3)
        self.speed.setValue(5)
        self.speed.setEnabled(True)
        self.speed.setToolTip('Included in generated missions as a speed command.')
        self.altitude_mode.setCurrentIndex(0)
        self.map.points = []
        self.map.boundary = []
        self.map.holes = []
        self.map.history = []
        self.map.drag = None
        self.map.tool = 'pan'
        self.map.follow = True
        self.map.center = Point(13.05, 80.25)
        self.map.scale = 0.8
        self.map.targets = []
        self.map.fleet = []
        self._reset_vehicle_state()
        self._set_label(self.connection, 'Connecting to MAVROS')
        self._set_label(self.state, 'Waiting for vehicle telemetry')
        self._set_label(self.eta, 'Survey complete —\nLanded after RTL —')
        self._set_label(self.progress, 'Waypoint —')
        self._set_label(self.alert, '')
        self._set_label(self.terrain_status, 'Terrain: waiting for flight controller')
        self._set_label(self.telemetry_details, 'GPS — · Above Home — · Above terrain — · speed — · battery —')
        self._set_label(self.battery_needed_label, 'Battery needed to finish mission and RTL —')
        self.mode_choice.setCurrentText('AUTO')
        self.events.clear()
        self.swarm_log.clear()
        self.stack.setCurrentIndex(0)
        self.map.set_view_mode('plan')
        self.render_table()
        self.render_swarm()
        self.update_flight_actions()
        self.statusBar().showMessage('Select a connection or attach to existing MAVROS', 12000)

    def plan_changed(self):
        self.imported_rows = None
        self.imported_mission = None
        self.speed.setEnabled(True)
        self.speed.setToolTip('Included in generated missions as a speed command.')
        self.render_table()

    def use_terrain_altitude(self):
        return self.altitude_mode.currentText() == 'Terrain'

    def _altitude_mode_changed(self):
        self.survey_label.setText('Survey above terrain (m)' if self.use_terrain_altitude() else 'Survey above Home (m)')
        self.plan_changed()

    def update_terrain_data(self):
        points = list(self.map.points) + list(self.map.boundary)
        if self.boundary is not None:
            points.extend(self.boundary.outer)
        if not points and self.map.center is not None:
            points = [self.map.center]
        if not points:
            self.fail('Select a boundary, waypoints, or map area before updating terrain data.')
            return
        tiles = sorted({
            f"{'N' if floor(p.lat) >= 0 else 'S'}{abs(floor(p.lat)):02d}"
            f"{'E' if floor(p.lon) >= 0 else 'W'}{abs(floor(p.lon)):03d}"
            for p in points
        })
        self.message(f"Updating terrain data for {', '.join(tiles)}...")

        def download():
            cache_dir = Path.home() / '.cache' / 'mavros' / 'terrain' / 'SRTM3'
            cache_dir.mkdir(parents=True, exist_ok=True)
            updated = []
            try:
                for tile in tiles:
                    url = f'https://s3.amazonaws.com/elevation-tiles-prod/skadi/{tile[:3]}/{tile}.hgt.gz'
                    with urllib.request.urlopen(url, timeout=30) as resp:
                        data = gzip.decompress(resp.read())
                    (cache_dir / f'{tile}.hgt').write_bytes(data)
                    updated.append(f'{tile}.hgt')
                self.bridge.result.emit(f"Updated terrain data: {', '.join(updated)}")
            except Exception as error:
                self.bridge.result.emit(f'Terrain data update failed: {error}')

        threading.Thread(target=download, daemon=True).start()

    def render_table(self):
        try:
            mission = self.imported_mission or build_mission(
                self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value(),
                terrain=self.use_terrain_altitude())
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
            home = self.snapshot.get('home') or self.snapshot.get('position')
            self.map.points = generate_grid(boundary, self.spacing.value(), self.margin.value(),
                                            self.angle.value(), home=home)
            self.plan_changed()
            self.map.update()
            self.message(f'Generated {len(self.map.points)} route points')
        except Exception as error:
            self.fail(error)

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
            self.plan_changed()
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
                    self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value(),
                    terrain=self.use_terrain_altitude())
                write_waypoints(path, mission)
                self.message('Mission exported')
            except Exception as error:
                self.fail(error)

    def pull(self):
        self.worker.node.pull(lambda result, error: self.bridge.result.emit(error or
            (f'Read {result.wp_received} items from FC' if result.success else 'FC mission read failed')))

    def upload(self):
        data = self.snapshot
        if not self.connected_now() or data.get('armed') or time.monotonic()-data.get('last_fix', 0)>STALE_TIMEOUT:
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
                self.map.points, self.takeoff.value(), self.survey.value(), self.speed.value(),
                terrain=self.use_terrain_altitude())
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
        self.upload_version = self.worker.node.mission_version()
        self.message('Uploading mission')
        rows = controller_rows(items, data['home'])
        worker = self.worker
        worker.node.push(rows, lambda result, error: self._uploaded(worker, items, len(rows), result, error))

    def _uploaded(self, worker, items, count, result, error):
        if error or not result or not result.success or result.wp_transfered != count:
            self.upload_pending = False
            self.bridge.result.emit(error or 'Mission transfer was incomplete')
            return
        self.upload_version = worker.node.mission_version()
        worker.node.pull(lambda pulled, problem: self._verified(worker, items, pulled, problem))

    def _verified(self, worker, items, result, error):
        if error or not result or not result.success:
            self.upload_pending = False
            self.bridge.result.emit(error or 'Mission readback failed')
            return
        if self.worker is not worker:
            self.upload_pending = False
            return
        self.bridge.verify.emit(items, self.upload_version)

    def _verify_ui(self, items, previous_version):
        deadline = time.monotonic() + 5
        worker = self.worker

        def check():
            if self.worker is not worker:
                self.upload_pending = False
                return
            actual, version = worker.node.mission_snapshot()
            if version <= previous_version and time.monotonic() < deadline:
                QTimer.singleShot(300, check)
                return
            mismatch = (compare(items, actual) if version > previous_version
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
        vehicle_mode = self.snapshot.get('mode')
        key = (mode, armed, vehicle_mode)
        if key == getattr(self, '_last_flight_actions', None):
            return
        self._last_flight_actions = key
        self.mode_action.setText('Start mission' if mode == 'AUTO' and armed else
                                 'Prepare mission' if mode == 'AUTO' else 'Set ' + mode)
        self.arm_action.setText('Disarm' if armed else 'Arm')
        self.takeoff_action.setVisible(mode == 'GUIDED')
        self.takeoff_action.setEnabled(armed and vehicle_mode == 'GUIDED')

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
        if mode in ('RTL', 'LAND'):
            self.upload_pending = False
            self.auto_option_write_pending = False
            self.worker.node.cancel_requests({'mission/push', 'mission/pull', 'cmd/arming', 'cmd/takeoff', 'param/set'})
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
                self.bridge.result.emit(error or 'Flight controller rejected GUIDED mode.')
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
        if (time.monotonic() - self.snapshot.get('last_fix', 0) > STALE_TIMEOUT or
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
            _, commands = split_home(mission)
            if not commands or commands[0].command != 22:
                self.fail('Ground AUTO requires TAKEOFF as the first mission command.')
                return
            self.worker.node.get_param('AUTO_OPTIONS', lambda result, error:
                                       self.bridge.auto_options.emit(result, error))
            return
        self._confirm_start_auto()

    def _start_auto_option_read(self, result, error):
        if error or not result or len(result.values) != 1 or result.values[0].type != 2:
            self.auto_option_write_pending = False
            self.bridge.result.emit(error or 'Cannot verify AUTO_OPTIONS; AUTO takeoff was not started.')
            return
        options = result.values[0].integer_value
        self.fc_params['AUTO_OPTIONS'] = options
        if not options & 2:
            if self.auto_option_write_pending:
                self.auto_option_write_pending = False
                self.fail('AUTO_OPTIONS readback did not enable ground takeoff.')
                return
            if not self.confirm('Prepare AUTO', 'Enable takeoff without raising transmitter throttle?'):
                return
            value = options | 2
            self.auto_option_write_pending = True
            self.worker.node.set_param('AUTO_OPTIONS', value, True, lambda written, problem:
                                       self.bridge.auto_option_written.emit(written, problem))
            return
        self.auto_option_write_pending = False
        if not self.snapshot.get('armed'):
            self.message('AUTO takeoff ready. Arm the aircraft, then press Start mission.')
            return
        if not self.connected_now() or not self.snapshot.get('armed'):
            self.bridge.result.emit('Vehicle disarmed or disconnected before AUTO could start.')
            return
        self._confirm_start_auto()

    def _auto_option_written(self, result, error):
        if error or not result or not result.success:
            self.auto_option_write_pending = False
            self.fail(error or 'AUTO_OPTIONS write failed; AUTO takeoff was not started.')
            return
        self.worker.node.get_param('AUTO_OPTIONS', lambda read, problem:
                                   self.bridge.auto_options.emit(read, problem))

    def _confirm_start_auto(self):
        choice = QMessageBox.question(self, 'Start AUTO',
            'Selected vehicle: ' + self.worker.node.prefix +
            '\nEntering AUTO may start takeoff immediately. Continue?')
        if choice == QMessageBox.Yes:
            self.set_mode('AUTO')

    def telemetry(self, data):
        token = data.get('_token')
        if token is not None and token != self._worker_token:
            return
        self.snapshot = data
        armed = bool(data.get('armed'))
        if self.last_battery_armed and not armed:
            # Disarmed after flight: clear any leftover mission/auto-start flags for a clean next launch.
            self.upload_pending = False
            self.auto_option_write_pending = False
            self.pending_command = None
            self.worker.node.cancel_requests({'cmd/arming', 'cmd/takeoff', 'mission/push'})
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
        mission = data.get('mission') or []
        mission_version = data.get('mission_version')
        if mission_version != self._last_mission_version:
            self._last_mission_version = mission_version
            self.map.set_mission(
                [item.point for item in mission if item.command == 16],
                [index for index, item in enumerate(mission) if item.command == 16])
        self.map.set_vehicle(data)
        if data.get('connected') and not self.telemetry_requested and now - self._last_telemetry_request_at >= 6:
            self.telemetry_requested = True
            self._last_telemetry_request_at = now
            token = self._worker_token

            def telemetry_started(result, error):
                if token != self._worker_token:
                    return
                if error:
                    self.telemetry_requested = False
                self.bridge.result.emit(
                    error or ('MAVROS telemetry active' if result and result.success else
                              'MAVROS extended-state stream was rejected'))

            self.worker.node.start_telemetry(telemetry_started)
        if not data.get('connected'):
            self.telemetry_requested = False
            self.upload_pending = False
            self.auto_option_write_pending = False
        param_names = ('WP_SPD', 'WP_SPD_UP', 'RTL_ALT_M', 'RTL_SPEED_MS',
                       'RTL_LOIT_TIME', 'LAND_SPD_MS', 'RTL_ALT_FINAL_M', 'AUTO_OPTIONS')
        missing_params = [name for name in param_names if name not in self.fc_params]
        if data.get('connected') and (not self.params_requested or
                                      (missing_params and now - self.last_param_request > 20) or
                                      now - self.last_param_request > 120):
            targets = param_names if not self.params_requested or now - self.last_param_request > 120 else missing_params
            self.params_requested = True
            self.last_param_request = now
            for name in targets:
                self.worker.node.get_param(name, lambda result, error, name=name:
                    self._remember_param(name, result, error))
        if not data.get('connected'):
            self.params_requested = False
        self._set_label(self.connection, self._connection_text())
        landed = {1: 'Landed', 2: 'In flight', 3: 'Taking off', 4: 'Landing'}.get(data.get('landed'), 'Flight state —')
        self._set_label(self.state, f"{data.get('mode') or 'No mode'} · {'Armed' if data.get('armed') else 'Disarmed'} · {landed}")
        self._set_label(self.progress, 'Active mission item ' + str(data.get('sequence', 0)))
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
        if now - self._last_telemetry_details_at >= 0.25:
            self._last_telemetry_details_at = now
            battery_text = f'{battery * 100:.0f}%' if battery is not None and isfinite(battery) and battery >= 0 else '—'
            voltage = data.get('battery_voltage')
            current = data.get('battery_current')
            voltage_text = f'{voltage:.1f} V' if voltage is not None else '—'
            current_text = f'{current:.1f} A' if current is not None else '—'
            position = data.get('position')
            position_text = f'{position.lat:.6f}, {position.lon:.6f}' if position else '—'
            altitude = data.get('altitude')
            above_terrain = terrain_altitude(data.get('terrain_height'),
                                              data.get('last_terrain_report', 0), now)
            speed = data.get('speed')
            self._set_label(
                self.telemetry_details,
                f"GPS fix {data.get('fix_type') if data.get('fix_type') is not None else 'unknown'} · "
                f"satellites {data.get('satellites') if data.get('satellites') is not None else 'unknown'} · {position_text}\n"
                f"Above Home {f'{altitude:.1f} m' if altitude is not None else '—'} · "
                f"Above terrain {f'{above_terrain:.1f} m' if above_terrain is not None else '—'} · "
                f"speed {f'{speed:.1f} m/s' if speed is not None else '—'} · "
                f"battery {battery_text} · {voltage_text} · {current_text}")

    def update_vehicle_alerts(self):
        if not self.connected_now():
            self._set_label(self.terrain_status, 'Terrain: waiting for flight controller')
            self._set_label(self.alert, '')
            return
        data = self.snapshot
        pending = data.get('terrain_pending')
        warning = data.get('message', '')
        waiting_warning = warning.lower().strip() == 'prearm: waiting for terrain data'
        terrain_report_time = data.get('last_terrain_report', 0)
        if waiting_warning and pending == 0 and terrain_report_time > data.get('last_warning_time', 0):
            warning = ''
        self._set_label(self.alert, warning)
        if pending is None or (waiting_warning and warning and pending == 0):
            terrain_status = 'Waiting for a terrain report'
        elif pending > 0:
            terrain_status = f'{pending} blocks pending'
        else:
            terrain_status = 'No blocks pending'
        self._set_label(self.terrain_status, f'Terrain: {terrain_status}')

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
        battery_text = 'Battery needed to finish mission and RTL —'
        self.update_vehicle_alerts()
        self.update_flight_actions()
        self.map.refresh_staleness()
        if self.pending_command and time.monotonic() > self.pending_command[2]:
            self.message('Vehicle did not confirm ' + str(self.pending_command[1]))
            self.pending_command = None
        stale = time.monotonic() - data.get('last_fix', 0) > STALE_TIMEOUT
        self._set_label(self.connection, self._connection_text())
        if not self.connected_now() or stale:
            if not self.connected_now() and data:
                self.telemetry_requested = False
                self.params_requested = False
                self.upload_pending = False
                self.auto_option_write_pending = False
            planned = survey_duration(self.map.points, self.speed.value(), data.get('home'))
            survey_text = f'~{int(planned//60)}m {int(planned%60)}s' if planned is not None else '—'
            self._set_label(self.eta, 'Survey complete ' + survey_text + '\nLanded after RTL —')
            self._set_label(self.battery_needed_label, battery_text)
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
        measured_speed = data.get('speed')
        if data.get('mode') == 'AUTO' and measured_speed is not None and measured_speed > 0.5:
            speed = min(speed, max(0.5, measured_speed))
        survey, total, hover = estimate(
            start, points, data.get('home'), speed, data.get('altitude'),
            self.fc_params.get('WP_SPD_UP'), self.fc_params.get('RTL_ALT_M'),
            self.fc_params.get('RTL_SPEED_MS'),
            (self.fc_params.get('RTL_LOIT_TIME') or 0) / 1000,
            self.fc_params.get('LAND_SPD_MS'), self.fc_params.get('RTL_ALT_FINAL_M'))
        needed = battery_needed(total, data.get('battery'), data.get('battery_current'),
                                data.get('battery_capacity'), list(self.battery_samples))
        if needed is not None:
            battery_text = f'Battery needed to finish mission and RTL ~{needed:.0f}%'
        self._set_label(self.battery_needed_label, battery_text)
        fmt = lambda seconds: f'{int(seconds//60)}m {int(seconds%60)}s'
        if data.get('landed') == 1 and not data.get('armed') and mission:
            self._set_label(
                self.eta,
                'Mission stopped · landed' if sequence < len(mission) - 1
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
        self._set_label(self.eta, 'Survey complete ' + survey_text + '\nLanded after RTL ' + landing_text)

    # ---- multi-drone: added drones, slaves and triggered locations ----
    def build_swarm_page(self):
        page = QWidget()
        self.stack.addWidget(page)
        layout = QVBoxLayout(page)
        top = QHBoxLayout()
        self.button('Add drone', self.add_drone, top)
        self.button('Remove selected', self.remove_drone, top)
        self.button('Reset selected slave', self.reset_slave, top)
        layout.addLayout(top)
        self.fleet_table = QTableWidget(0, 10)
        self.fleet_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.fleet_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.fleet_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.fleet_table.setHorizontalHeaderLabels(
            ['Drone', 'Role', 'Link', 'Armed', 'Mode', 'Above Home', 'Target Alt/Spd', 'Battery', 'State', 'Locations'])
        self.fleet_table.horizontalHeader().setStretchLastSection(True)
        self.fleet_table.itemSelectionChanged.connect(self.update_swarm_actions)
        layout.addWidget(self.fleet_table, 1)
        controls = QHBoxLayout()
        self.swarm_selected_label = QLabel('Select an added drone above')
        controls.addWidget(self.swarm_selected_label)
        self.swarm_mode_choice = QComboBox()
        self.swarm_mode_choice.addItems(['GUIDED', 'AUTO', 'LOITER', 'RTL', 'LAND'])
        controls.addWidget(self.swarm_mode_choice)
        self.swarm_mode_action = self.button('Set mode', self.set_selected_drone_mode, controls)
        self.swarm_arm_action = self.button('Arm', self.toggle_selected_drone_arm, controls)
        self.swarm_land_action = self.button('LAND', lambda: self.set_selected_drone_mode('LAND'), controls)
        self.swarm_rtl_action = self.button('RTL', lambda: self.set_selected_drone_mode('RTL'), controls)
        self.button('LAND all slaves', lambda: self.command_all_slaves('LAND'), controls)
        self.button('RTL all slaves', lambda: self.command_all_slaves('RTL'), controls)
        layout.addLayout(controls)
        slave_params = QHBoxLayout()
        slave_params.addWidget(QLabel('Selected slave alt (m):'))
        self.selected_slave_alt = self.spin(self.settings.altitude, 0.5, 1000)
        self.selected_slave_alt.valueChanged.connect(self._set_selected_slave_altitude)
        slave_params.addWidget(self.selected_slave_alt)
        slave_params.addWidget(QLabel('speed (m/s):'))
        self.selected_slave_speed = self.spin(self.settings.speed, 0.1, 20)
        self.selected_slave_speed.valueChanged.connect(self._set_selected_slave_speed)
        self.selected_slave_speed.editingFinished.connect(self._apply_selected_slave_speed)
        slave_params.addWidget(self.selected_slave_speed)
        slave_params.addStretch(1)
        layout.addLayout(slave_params)
        self._last_selected_slave_id = None
        self.update_swarm_actions()
        form = QFormLayout()
        self.hover_spin = self.spin(self.settings.hover, 1, 600)
        self.altitude_spin = self.spin(self.settings.altitude, 0.5, 1000)
        self.speed_spin = self.spin(self.settings.speed, 0.1, 20)
        self.terrain_check = QCheckBox('Above terrain (needs terrain data)')
        self.hover_spin.valueChanged.connect(lambda value: setattr(self.settings, 'hover', value))
        self.altitude_spin.valueChanged.connect(lambda value: setattr(self.settings, 'altitude', value))
        self.speed_spin.valueChanged.connect(lambda value: setattr(self.settings, 'speed', value))
        self.speed_spin.editingFinished.connect(self.apply_slave_speed)
        self.terrain_check.toggled.connect(lambda value: setattr(self.settings, 'terrain', value))
        form.addRow('Hover at each location (s)', self.hover_spin)
        form.addRow('Default slave altitude (m)', self.altitude_spin)
        form.addRow('Default slave speed (m/s)', self.speed_spin)
        form.addRow('', self.terrain_check)
        layout.addLayout(form)
        trigger_row = QHBoxLayout()
        self.source_choice = QComboBox()
        trigger_row.addWidget(self.source_choice, 1)
        self.button('Trigger location', self.trigger_location, trigger_row)
        layout.addLayout(trigger_row)
        self.refresh_sources()
        layout.addWidget(QLabel('Triggered locations'))
        self.trigger_table = QTableWidget(0, 6)
        self.trigger_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.trigger_table.setHorizontalHeaderLabels(['#', 'Time', 'Latitude', 'Longitude', 'Slave', 'Status'])
        self.trigger_table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.trigger_table, 1)
        layout.addWidget(QLabel('Swarm events'))
        self.swarm_log = QPlainTextEdit()
        self.swarm_log.setReadOnly(True)
        self.swarm_log.setMaximumBlockCount(500)
        self.swarm_log.setMaximumHeight(120)
        layout.addWidget(self.swarm_log)

    def refresh_sources(self):
        current = self.source_choice.currentData()
        self.source_choice.clear()
        self.source_choice.addItem('Master (main vehicle) position', 'primary')
        for drone in self.fleet.values():
            if drone.role == 'master':
                self.source_choice.addItem(drone.name + ' position', drone.id)
        self.source_choice.addItem('Manual latitude, longitude…', 'manual')
        index = self.source_choice.findData(current)
        self.source_choice.setCurrentIndex(index if index >= 0 else 0)

    def _next_fleet_slot(self):
        used_namespaces = {self.worker.node.prefix}
        used_namespaces.update(d.worker.node.prefix for d in self.fleet.values())
        slot = 1
        while (f'/slave{slot}' in used_namespaces or
               f'/mavplanner_sitl_{slot + 1}/mavros' in used_namespaces):
            slot += 1
        return slot

    def add_drone(self):
        slot = self._next_fleet_slot()
        drone_id = self.fleet_next
        base = self.snapshot.get('home') or self.snapshot.get('position')
        used_sysids = set()
        if self.is_sitl:
            used_sysids.add(self.system_id)
        used_sysids.update(d.system_id for d in self.fleet.values() if d.is_sitl)
        default_sysid = min(255, slot + 1)
        while default_sysid in used_sysids and default_sysid < 255:
            default_sysid += 1
        fleet_defaults = {
            'title': 'Add drone',
            'name': f'Slave {slot}',
            'namespace': f'slave{slot}',
            'system': default_sysid,
            'slave_altitude': self.settings.altitude,
            'slave_speed': self.settings.speed,
        }
        if base is not None:
            fleet_defaults['latitude'] = base.lat
            fleet_defaults['longitude'] = min(180.0, base.lon + 0.00005 * slot)
        dialog = ConnectionDialog(self, fleet=fleet_defaults)
        if not dialog.exec_():
            return
        values = dialog.values()
        owned, sim_dir = [], None
        try:
            instance = slot + 1
            planned_target = target_namespace(values, instance=instance)
            prefix = '/' + planned_target.strip('/')
            if prefix == self.worker.node.prefix or any(d.worker.node.prefix == prefix for d in self.fleet.values()):
                raise ValueError(f'{prefix} is already in use by another drone. Give this drone its own MAVROS namespace.')
            if values['selected'] == SITL:
                used_sysids = set()
                if self.is_sitl:
                    used_sysids.add(self.system_id)
                used_sysids.update(d.system_id for d in self.fleet.values() if d.is_sitl)
                if values['system'] in used_sysids:
                    raise ValueError(
                        f"System ID {values['system']} is already in use by another SITL drone. "
                        'Choose a unique System ID.')
            check_terrain_server(values)
            target, sim_dir = launch_connection(values, owned, instance=instance)
            worker = RosWorker(target, lambda snapshot, i=drone_id: self.bridge.fleet.emit(i, snapshot),
                               node_name=f'mavplanner_drone{drone_id}')
        except Exception as error:
            stop_processes(owned)
            if sim_dir:
                sim_dir.cleanup()
            self.fail(error)
            return
        self.fleet_next += 1
        slave = None
        if values['role'] == 'slave':
            slave = Slave(values['name'], worker.node, values['quota'], self.settings, say=self.message,
                          altitude=values['slave_altitude'], speed=values['slave_speed'])
            self.swarm.slaves.append(slave)
        drone = FleetDrone(drone_id, values['name'], values['role'], worker, owned, sim_dir,
                           CONNECTION_NAMES[values['selected']], slave,
                           system_id=values['system'], is_sitl=(values['selected'] == SITL))
        self.fleet[drone_id] = drone
        self.refresh_sources()
        self.message(f"Added {values['role']} {drone.name} on {worker.node.prefix}" +
                     (f" (sysid {values['system']})" if values['selected'] in (SITL,) else '') +
                     (f" (reaches up to {values['quota']} locations)" if slave else ''))
        self.render_swarm()

    def selected_drone(self):
        row = self.fleet_table.currentRow()
        drones = list(self.fleet.values())
        return drones[row - 1] if 1 <= row <= len(drones) else None

    def update_swarm_actions(self):
        drone = self.selected_drone()
        live = bool(drone and drone.live())
        armed = bool(drone and drone.snapshot.get('armed'))
        is_slave = bool(drone and drone.slave is not None)
        self.swarm_selected_label.setText(f'Selected: {drone.name}' if drone else 'Select an added drone above')
        self.swarm_mode_choice.setEnabled(live)
        self.swarm_mode_action.setEnabled(live)
        self.swarm_arm_action.setEnabled(live)
        self.swarm_arm_action.setText('Disarm' if armed else 'Arm')
        self.swarm_land_action.setEnabled(live)
        self.swarm_rtl_action.setEnabled(live)
        self.selected_slave_alt.setEnabled(is_slave)
        self.selected_slave_speed.setEnabled(is_slave)
        selected_id = drone.id if is_slave else None
        if selected_id != self._last_selected_slave_id:
            self._last_selected_slave_id = selected_id
            if is_slave:
                self.selected_slave_alt.blockSignals(True)
                self.selected_slave_speed.blockSignals(True)
                self.selected_slave_alt.setValue(drone.slave.target_altitude)
                self.selected_slave_speed.setValue(drone.slave.target_speed)
                self.selected_slave_alt.blockSignals(False)
                self.selected_slave_speed.blockSignals(False)

    def _set_selected_slave_altitude(self, value):
        drone = self.selected_drone()
        if drone and drone.slave is not None:
            drone.slave.altitude = value
            self.render_swarm()

    def _set_selected_slave_speed(self, value):
        drone = self.selected_drone()
        if drone and drone.slave is not None:
            drone.slave.speed = value
            self.render_swarm()

    def _apply_selected_slave_speed(self):
        drone = self.selected_drone()
        if drone and drone.slave is not None and drone.live():
            drone.slave.apply_speed()

    def _drone_command_result(self, drone_name, action, accepted, error):
        if error or not accepted:
            self.bridge.result.emit(f'{drone_name}: {error or action + " rejected by flight controller"}')
        else:
            self.bridge.result.emit(f'{drone_name}: {action} accepted')

    def set_selected_drone_mode(self, mode=None):
        drone = self.selected_drone()
        if drone is None:
            self.fail('Select an added drone in the table first.')
            return
        if not drone.live():
            self.fail(f'{drone.name} is not connected.')
            return
        target_mode = mode or self.swarm_mode_choice.currentText()
        if target_mode in ('GUIDED', 'AUTO', 'RTL', 'LAND') and not self.confirm(
                target_mode, f'Switch {drone.name} to {target_mode}?'):
            return
        if drone.slave is not None:
            drone.slave.on_manual_mode(target_mode)
        drone.worker.node.mode(
            target_mode,
            lambda result, error, name=drone.name, m=target_mode: self._drone_command_result(
                name, m, bool(result and result.mode_sent), error))
        self.render_swarm()

    def toggle_selected_drone_arm(self):
        drone = self.selected_drone()
        if drone is None:
            self.fail('Select an added drone in the table first.')
            return
        if not drone.live():
            self.fail(f'{drone.name} is not connected.')
            return
        armed = not bool(drone.snapshot.get('armed'))
        if not armed and drone.snapshot.get('landed') != 1:
            self.fail('Ground disarm requires landed telemetry.')
            return
        if armed and not self.confirm('Arm drone', f'Arm {drone.name}?'):
            return
        label = 'Arm' if armed else 'Disarm'
        drone.worker.node.arm(
            armed,
            lambda result, error, name=drone.name, action=label: self._drone_command_result(
                name, action, bool(result and result.success), error))

    def command_all_slaves(self, mode):
        slaves = [d for d in self.fleet.values() if d.slave is not None and d.live()]
        if not slaves:
            self.fail('No connected slave drones available.')
            return
        names = ', '.join(d.name for d in slaves)
        if not self.confirm(f'{mode} all slaves', f'Switch {names} to {mode}?'):
            return
        for drone in slaves:
            drone.slave.on_manual_mode(mode)
            drone.worker.node.mode(
                mode,
                lambda result, error, name=drone.name, m=mode: self._drone_command_result(
                    name, m, bool(result and result.mode_sent), error))
        if mode in ('RTL', 'LAND'):
            for trigger in self.swarm.triggers:
                if trigger.slave is None and trigger.status == 'Waiting for a slave':
                    trigger.status = 'Cancelled'
        self.render_swarm()

    def apply_slave_speed(self):
        for drone in self.fleet.values():
            if drone.slave is not None and drone.live():
                drone.slave.apply_speed()

    def remove_drone(self):
        drone = self.selected_drone()
        if drone is None:
            self.fail('Select an added drone. The main vehicle is changed with Connect and Disconnect.')
            return
        if drone.snapshot.get('armed') or (drone.slave and drone.slave.state != 'Idle'):
            self.fail('Land and disarm this drone before removing it.')
            return
        if drone.slave in self.swarm.slaves:
            self.swarm.slaves.remove(drone.slave)
        drone.close()
        del self.fleet[drone.id]
        self.refresh_sources()
        self.message('Removed ' + drone.name)
        self.render_swarm()

    def reset_slave(self):
        drone = self.selected_drone()
        if drone is None or drone.slave is None:
            self.fail('Select a slave drone to reset.')
            return
        drone.slave.reset()
        self.message(drone.name + ' reset to idle')

    def fleet_telemetry(self, drone_id, data):
        drone = self.fleet.get(drone_id)
        if drone is None:
            return
        drone.snapshot = data
        if drone.slave is not None:
            drone.slave.snapshot = data
        if data.get('connected') and not drone.telemetry_requested and time.monotonic() - drone.last_telemetry_request_at >= 6:
            drone.telemetry_requested = True
            drone.last_telemetry_request_at = time.monotonic()

            def drone_telemetry_started(_result, error, target_drone=drone):
                if error:
                    target_drone.telemetry_requested = False
                    self.bridge.result.emit(f'{target_drone.name}: {error}')

            drone.worker.node.start_telemetry(drone_telemetry_started)
        if not data.get('connected') or not drone.live():
            drone.telemetry_requested = False
        status = data.get('message', '')
        if status and status != drone.last_warning:
            drone.last_warning = status
            self.message(f'{drone.name} FC: {status}')

    def trigger_from_master(self):
        """Fly-tab trigger: always uses the main vehicle's current position."""
        if not self.swarm.slaves:
            self.message('No slave drone added yet. The location is listed and waits for one.')
        self.trigger_point('primary')

    def trigger_location(self):
        self.trigger_point(self.source_choice.currentData())

    def trigger_point(self, source):
        if source == 'manual':
            text, accepted = QInputDialog.getText(self, 'Trigger location',
                                                  'Latitude, longitude (e.g. 12.959571, 80.054060):')
            if not accepted:
                return
            values = re.findall(r'[-+]?\d+(?:\.\d+)?', text)
            try:
                if len(values) < 2:
                    raise ValueError('Enter a latitude and a longitude.')
                point = Point(float(values[0]), float(values[1]))
            except ValueError as error:
                self.fail(error)
                return
            label = 'Manual'
        else:
            drone = None if source == 'primary' else self.fleet.get(source)
            snapshot = self.snapshot if source == 'primary' else (drone.snapshot if drone else {})
            point = snapshot.get('position')
            if point is None:
                self.fail('That drone has no GPS position yet.')
                return
            label = 'Master' if source == 'primary' else drone.name
        self.swarm.trigger(point, label)
        self.render_swarm()

    def fleet_tick(self):
        try:
            self.swarm.tick()
        except Exception as error:
            self.message(f'Swarm error: {error}')
        self.render_swarm()

    def render_swarm(self):
        def link(live, connected):
            return 'connected' if live else 'stale' if connected else 'disconnected'

        def cells(name, role, live, data, state, locations, slave=None):
            battery = data.get('battery')
            altitude = data.get('altitude')
            armed_text = ('Armed' if data.get('armed') else 'Disarmed') if data.get('connected') else '—'
            target_text = f'{slave.target_altitude:.1f} m / {slave.target_speed:.1f} m/s' if slave else '—'
            return [name, role, link(live, data.get('connected')), armed_text, data.get('mode') or '—',
                    f'{altitude:.1f} m' if altitude is not None else '—', target_text,
                    f'{battery * 100:.0f}%' if battery is not None and isfinite(battery) and battery >= 0 else '—',
                    state, locations]

        rows = [tuple(cells('Main vehicle', 'Master', self.connected_now(), self.snapshot, '—', '—'))]
        for drone in self.fleet.values():
            slave = drone.slave
            rows.append(tuple(cells(drone.name, 'Slave' if slave else 'Master', drone.live(), drone.snapshot,
                                    slave.state if slave else '—',
                                    f'{slave.assigned}/{slave.quota}' if slave else '—', slave)))
        if rows != self._last_fleet_rows:
            selected = self.fleet_table.currentRow()
            if self.fleet_table.rowCount() != len(rows):
                self.fleet_table.setRowCount(len(rows))
            for row, values in enumerate(rows):
                for column, value in enumerate(values):
                    text = str(value)
                    existing = self.fleet_table.item(row, column)
                    if existing is None:
                        self.fleet_table.setItem(row, column, QTableWidgetItem(text))
                    elif existing.text() != text:
                        existing.setText(text)
            if 0 <= selected < len(rows) and self.fleet_table.currentRow() != selected:
                self.fleet_table.selectRow(selected)
            self._last_fleet_rows = rows
        self.update_swarm_actions()
        triggers = self.swarm.triggers
        trigger_rows = [
            (str(trigger.id), trigger.stamp, f'{trigger.point.lat:.6f}', f'{trigger.point.lon:.6f}',
             trigger.slave.name if trigger.slave else '—', trigger.status)
            for trigger in triggers
        ]
        if trigger_rows != self._last_trigger_rows:
            if self.trigger_table.rowCount() != len(trigger_rows):
                self.trigger_table.setRowCount(len(trigger_rows))
            for row, values in enumerate(trigger_rows):
                for column, value in enumerate(values):
                    existing = self.trigger_table.item(row, column)
                    if existing is None:
                        self.trigger_table.setItem(row, column, QTableWidgetItem(value))
                    elif existing.text() != value:
                        existing.setText(value)
            self._last_trigger_rows = trigger_rows
        self._set_label(
            self.swarm_status,
            (' · '.join(f'{s.name}: {s.state} ({s.assigned}/{s.quota})' for s in self.swarm.slaves) +
             f' · {len(triggers)} triggered') if self.swarm.slaves else 'No slave drones added (Swarm tab)')
        self.map.set_overlays(
            [(t.id, t.point, t.status) for t in triggers],
            [(d.name, d.snapshot['position'], d.snapshot.get('heading'),
              '#7a4fd1' if d.slave else '#dc4e3e')
             for d in self.fleet.values() if d.snapshot.get('position')])

    # ---- video feed: Herelink stream -> ML human detection -> slave trigger ----
    def build_video_page(self):
        page = QWidget()
        self.stack.addWidget(page)
        layout = QVBoxLayout(page)
        source_row = QHBoxLayout()
        source_row.addWidget(QLabel('Herelink stream'))
        self.video_source = QLineEdit('rtsp://192.168.43.1:8554/fpv_stream')
        self.video_source.setPlaceholderText('Herelink RTSP / UDP URL or camera index (e.g. rtsp://192.168.43.1:8554/fpv_stream)')
        source_row.addWidget(self.video_source, 1)
        layout.addLayout(source_row)
        controls = QHBoxLayout()
        self.video_start_btn = self.button('Start feed', self.start_video_feed, controls)
        self.video_stop_btn = self.button('Stop feed', self.stop_video_feed, controls)
        self.video_stop_btn.setEnabled(False)
        layout.addLayout(controls)
        self.video_status_label = QLabel('Video feed: idle (Herelink -> ML model -> display)')
        self.video_status_label.setWordWrap(True)
        layout.addWidget(self.video_status_label)
        self.video_display = QLabel('Processed ML video feed\n(No active stream)')
        self.video_display.setAlignment(Qt.AlignCenter)
        self.video_display.setMinimumHeight(260)
        self.video_display.setStyleSheet('background: #101820; color: #9fb3c8; border: 1px solid #304456; border-radius: 6px;')
        layout.addWidget(self.video_display, 1)
        self.detected_label = QLabel('Detected human location: —')
        self.detected_label.setWordWrap(True)
        layout.addWidget(self.detected_label)
        self.auto_trigger_check = QCheckBox('Auto-trigger slave when human is detected')
        layout.addWidget(self.auto_trigger_check)
        self.trigger_detected_btn = self.button('Trigger slave at detected location', self.trigger_detected_location, layout)
        self.trigger_detected_btn.setEnabled(False)

    def _on_video_status(self, text):
        self._set_label(self.video_status_label, text)
        if text.startswith('Video feed error:') or text == 'Video feed: stream ended':
            self.video_start_btn.setEnabled(True)
            self.video_stop_btn.setEnabled(False)

    def _on_video_frame(self, image):
        pixmap = QPixmap.fromImage(image)
        if not pixmap.isNull():
            scaled = pixmap.scaled(self.video_display.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.video_display.setPixmap(scaled)

    def process_ml_frame(self, frame):
        """Run ML human detection/localization on one BGR frame.

        Returns ``(annotated_frame, detection)`` where ``detection`` is
        ``(lat, lon, confidence)`` or ``None``.
        """
        return frame, None

    def on_ml_human_detected(self, lat, lon, confidence=None):
        point = Point(float(lat), float(lon))
        self._detected_target = point
        conf_text = f' ({float(confidence) * 100:.0f}%)' if confidence is not None else ''
        self._set_label(self.detected_label, f'Detected human location: {point.lat:.6f}, {point.lon:.6f}{conf_text}')
        self.trigger_detected_btn.setEnabled(True)
        now = time.monotonic()
        if self.auto_trigger_check.isChecked() and now - self._last_auto_trigger_at >= 5.0:
            self._last_auto_trigger_at = now
            self.trigger_detected_location()

    def trigger_detected_location(self):
        if self._detected_target is None:
            self.fail('No human location detected from the video feed yet.')
            return
        if not self.swarm.slaves:
            self.message('No slave drone added yet. The detected location is listed and waits for one.')
        self.swarm.trigger(self._detected_target, 'Video ML')
        self.render_swarm()

    def start_video_feed(self):
        if self._video_thread is not None and self._video_thread.is_alive():
            return
        source = self.video_source.text().strip()
        if not source:
            self.fail('Enter a Herelink video stream URL or camera index.')
            return
        try:
            import cv2
        except ImportError:
            self._on_video_status('Video feed unavailable: install opencv-python (cv2) to decode Herelink streams.')
            return
        capture_source = int(source) if source.isdigit() else source
        stop_event = threading.Event()
        self._video_stop = stop_event
        self.video_start_btn.setEnabled(False)
        self.video_stop_btn.setEnabled(True)
        self._on_video_status(f'Video feed: connecting to {source}...')

        def reader():
            cap = cv2.VideoCapture(capture_source)
            if not cap.isOpened():
                self.bridge.video_status.emit(f'Video feed error: could not open {source}')
                return
            self.bridge.video_status.emit(f'Video feed: streaming ({source})')
            try:
                while not stop_event.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        time.sleep(0.05)
                        continue
                    processed, detection = self.process_ml_frame(frame)
                    rgb = cv2.cvtColor(processed, cv2.COLOR_BGR2RGB)
                    h, w, ch = rgb.shape
                    image = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
                    self.bridge.video_frame.emit(image)
                    if detection is not None:
                        lat, lon = detection[0], detection[1]
                        conf = detection[2] if len(detection) > 2 else None
                        self.bridge.ml_detection.emit(float(lat), float(lon), conf)
            finally:
                cap.release()
                if not stop_event.is_set():
                    self.bridge.video_status.emit('Video feed: stream ended')

        self._video_thread = threading.Thread(target=reader, daemon=True)
        self._video_thread.start()

    def stop_video_feed(self):
        if self._video_stop is not None:
            self._video_stop.set()
        if self._video_thread is not None and self._video_thread.is_alive():
            self._video_thread.join(timeout=1.0)
        self._video_stop = None
        self._video_thread = None
        if hasattr(self, 'video_start_btn'):
            self.video_start_btn.setEnabled(True)
        if hasattr(self, 'video_stop_btn'):
            self.video_stop_btn.setEnabled(False)
        if hasattr(self, 'video_status_label'):
            self._on_video_status('Video feed: stopped')

    def closeEvent(self, event):
        self.stop_video_feed()
        for drone in list(self.fleet.values()):
            drone.close()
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

    def handle_signal(_signum, _frame):
        window.close()
        app.quit()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)
    # Periodic wake-up lets Python dispatch SIGINT/SIGTERM while Qt's C++ event loop runs.
    sig_timer = QTimer()
    sig_timer.start(200)
    sig_timer.timeout.connect(lambda: None)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
