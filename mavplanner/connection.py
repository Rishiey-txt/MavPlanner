"""Connection dialog and process launching, shared by the main vehicle and every added drone."""
import atexit
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from math import isfinite
from pathlib import Path

from PyQt5.QtWidgets import (
    QComboBox, QDialog, QFormLayout, QHBoxLayout, QLineEdit, QMessageBox, QPushButton,
)

from .flight_data import auto_serial_device, detected_serial_ports
from .widgets import CoordinateLineEdit, PasteableDoubleSpinBox, PasteableSpinBox

ATTACH, PHYSICAL, SITL = 0, 1, 2
CONNECTION_NAMES = ('External MAVROS', 'Physical Drone', 'SITL')


class ConnectionDialog(QDialog):
    """Attach to MAVROS, start a physical MAVROS link, or start SITL.

    With ``fleet`` set (a dict with title, name, namespace) the dialog also asks for the
    drone name, its role and, for slaves, how many locations it may be sent to.
    """

    def __init__(self, parent=None, fleet=None):
        super().__init__(parent)
        self.fleet = fleet
        self.setWindowTitle(fleet['title'] if fleet else 'Connect to a vehicle')
        form = self.form = QFormLayout(self)
        if fleet:
            self.name = QLineEdit(fleet['name'])
            self.role = QComboBox()
            self.role.addItems(['Slave', 'Master (survey)'])
            self.quota = PasteableSpinBox()
            self.quota.setRange(1, 50)
            self.quota.setValue(3)
            self.quota.setToolTip('How many triggered locations this slave may be sent to before it returns (RTL).')
            self.slave_altitude = PasteableDoubleSpinBox()
            self.slave_altitude.setRange(0.5, 1000.0)
            self.slave_altitude.setDecimals(1)
            self.slave_altitude.setValue(fleet.get('slave_altitude', 3.0))
            self.slave_speed = PasteableDoubleSpinBox()
            self.slave_speed.setRange(0.1, 20.0)
            self.slave_speed.setDecimals(1)
            self.slave_speed.setValue(fleet.get('slave_speed', 5.0))
            form.addRow('Drone name', self.name)
            form.addRow('Role', self.role)
            form.addRow('Locations to reach', self.quota)
            form.addRow('Slave altitude (m)', self.slave_altitude)
            form.addRow('Slave speed (m/s)', self.slave_speed)
            self.role.currentIndexChanged.connect(self._show_role_fields)
        self.choice = QComboBox()
        self.choice.addItems(['Attach to MAVROS', 'Physical Drone', 'Start Simulator'])
        self.namespace = QLineEdit(fleet['namespace'] if fleet else 'mavros')
        self.device = QLineEdit('/dev/ttyACM0')
        self.serial_choice = QComboBox()
        self.serial_choice.addItem('Auto', 'auto')
        self.serial_choice.addItem('Manual device path', 'manual')
        self.serial_row = QHBoxLayout()
        self.serial_row.addWidget(self.serial_choice, 1)
        self.refresh_serial = QPushButton('Refresh')
        self.serial_row.addWidget(self.refresh_serial)
        self.refresh_serial.clicked.connect(self._refresh_serial_ports)
        self._refresh_serial_ports()
        self.serial_choice.currentIndexChanged.connect(self._show_manual_device)
        self.baud = PasteableSpinBox()
        self.baud.setRange(9600, 921600)
        self.baud.setValue(57600)
        self.system = PasteableSpinBox()
        self.system.setRange(1, 255)
        self.system.setValue(fleet.get('system', 1) if fleet else 1)
        self.system.setToolTip('MAVLink System ID (SYSID) for this vehicle. Use a unique ID for each drone.')
        form.addRow('Connection', self.choice)
        form.addRow('MAVROS namespace', self.namespace)
        form.addRow('Serial device', self.serial_row)
        form.addRow('Manual path', self.device)
        form.addRow('Baud rate', self.baud)
        form.addRow('System ID', self.system)
        default_lat = f"{fleet['latitude']:.6f}" if fleet and 'latitude' in fleet else '13.05'
        default_lon = f"{fleet['longitude']:.6f}" if fleet and 'longitude' in fleet else '80.25'
        self.latitude = CoordinateLineEdit(default_lat)
        self.latitude.setMinimumWidth(190)
        self.latitude.setPlaceholderText('e.g. 13.05000000')
        self.longitude = CoordinateLineEdit(default_lon)
        self.longitude.setMinimumWidth(190)
        self.longitude.setPlaceholderText('e.g. 80.25000000')
        self.altitude = PasteableDoubleSpinBox()
        self.altitude.setRange(-100, 10000)
        self.altitude.setDecimals(1)
        self.altitude.setValue(0)
        self.heading = PasteableDoubleSpinBox()
        self.heading.setRange(-360, 360)
        self.heading.setDecimals(1)
        self.heading.setValue(0)
        form.addRow('SITL home latitude', self.latitude)
        form.addRow('SITL home longitude', self.longitude)
        form.addRow('SITL home altitude AMSL (m)', self.altitude)
        form.addRow('SITL home heading (° from north)', self.heading)
        self.paste_coordinates = QPushButton('Paste coordinates')
        self.paste_coordinates.setToolTip('Paste latitude and longitude from the clipboard')
        self.paste_coordinates.clicked.connect(self._paste_sitl_coordinates)
        form.addRow('', self.paste_coordinates)
        self.sitl_fields = (self.latitude, self.longitude, self.altitude, self.heading)
        self.choice.currentIndexChanged.connect(self._show_sitl_fields)
        self._show_sitl_fields(self.choice.currentIndex())
        if fleet:
            self._show_role_fields()
        accept = QPushButton('Connect')
        accept.clicked.connect(self._accept)
        form.addRow(accept)

    def _row_visible(self, field, visible):
        field.setVisible(visible)
        label = self.form.labelForField(field)
        if label:
            label.setVisible(visible)

    def _show_role_fields(self):
        is_slave = self.role.currentIndex() == 0
        self._row_visible(self.quota, is_slave)
        self._row_visible(self.slave_altitude, is_slave)
        self._row_visible(self.slave_speed, is_slave)

    def _refresh_serial_ports(self):
        selected = self.serial_choice.currentData()
        while self.serial_choice.count() > 2:
            self.serial_choice.removeItem(2)
        for path, label in detected_serial_ports():
            self.serial_choice.addItem(label, path)
        index = self.serial_choice.findData(selected)
        self.serial_choice.setCurrentIndex(index if index >= 0 else 0)

    def _show_manual_device(self):
        self._row_visible(self.device, self.choice.currentIndex() == PHYSICAL and
                          self.serial_choice.currentData() == 'manual')

    def _paste_sitl_coordinates(self):
        values = re.findall(r'[-+]?\d+(?:\.\d+)?', self.latitude.clipboard_text())
        if len(values) >= 2:
            self.latitude.setText(values[0])
            self.longitude.setText(values[1])
        else:
            QMessageBox.warning(self, 'Paste coordinates',
                                'Copy a latitude, longitude pair such as 12.959571, 80.054060.')

    def _show_sitl_fields(self, index):
        for field in self.sitl_fields:
            self._row_visible(field, index == SITL)
        self.paste_coordinates.setVisible(index == SITL)
        self.serial_choice.setVisible(index == PHYSICAL)
        self.refresh_serial.setVisible(index == PHYSICAL)
        label = self.form.labelForField(self.serial_row)
        if label:
            label.setVisible(index == PHYSICAL)
        self._show_manual_device()

    def _accept(self):
        if self.choice.currentIndex() == PHYSICAL and self.serial_choice.currentData() == 'auto':
            if auto_serial_device(detected_serial_ports()) is None:
                QMessageBox.warning(self, 'Serial device',
                    'Auto needs exactly one connected USB serial device. Select a device or enter a manual path.')
                return
        if self.choice.currentIndex() == SITL:
            try:
                lat = float(self.latitude.text().strip())
                lon = float(self.longitude.text().strip())
            except ValueError:
                QMessageBox.warning(self, 'SITL home position', 'Enter numeric latitude and longitude.')
                return
            if (not isfinite(lat) or not isfinite(lon) or
                    not -85 <= lat <= 85 or not -180 <= lon <= 180):
                QMessageBox.warning(self, 'SITL home position',
                                    'Latitude must be -85 to 85; longitude must be -180 to 180.')
                return
        if self.fleet and not self.name.text().strip():
            QMessageBox.warning(self, 'Drone name', 'Give the drone a name.')
            return
        self.accept()

    def values(self):
        selected = self.choice.currentIndex()
        result = {
            'selected': selected,
            'namespace': self.namespace.text().strip(),
            'serial': self.serial_choice.currentData(),
            'device': self.device.text().strip(),
            'baud': self.baud.value(),
            'system': self.system.value(),
            'altitude': self.altitude.value(),
            'heading': self.heading.value(),
        }
        if selected == SITL:
            result['latitude'] = float(self.latitude.text().strip())
            result['longitude'] = float(self.longitude.text().strip())
        if self.fleet:
            result['name'] = self.name.text().strip()
            result['role'] = 'slave' if self.role.currentIndex() == 0 else 'master'
            result['quota'] = self.quota.value()
            result['slave_altitude'] = self.slave_altitude.value()
            result['slave_speed'] = self.slave_speed.value()
        return result


def target_namespace(values, instance=1):
    if values['selected'] == SITL:
        return 'mavplanner_sitl/mavros' if instance == 1 else f'mavplanner_sitl_{instance}/mavros'
    return values['namespace'] or 'mavros'


def sitl_port(instance):
    """UDP port MAVProxy forwards to MAVROS for one SITL instance.

    sim_vehicle.py always opens its own outputs on 14550 + 10*instance and 14551 + 10*instance.
    Added drones therefore use ports in a separate range: sharing one of those defaults would make
    a drone's MAVROS receive another drone's telemetry (and commands would go to the wrong place).
    """
    if instance == 1:
        return int(os.environ.get('MAVPLANNER_SITL_MAVROS_PORT', '14551'))
    return 15000 + 10 * instance


def check_terrain_server(values):
    """Raise when a launched connection would lack the terrain server."""
    if values['selected'] in (PHYSICAL, SITL):
        executables = subprocess.run(
            ['ros2', 'pkg', 'executables', 'mavros_extras'],
            capture_output=True, text=True, timeout=5, check=True).stdout
        if 'mavros_extras terrain_server' not in executables:
            raise RuntimeError('MAVROS terrain server is unavailable. Start MavPlanner with '
                               'mavplanner/launch_desktop.sh after installing the terrain overlay.')


_ACTIVE_OWNED = []


def _register_owned(owned):
    if owned not in _ACTIVE_OWNED:
        _ACTIVE_OWNED.append(owned)


def cleanup_all_owned():
    for owned in list(_ACTIVE_OWNED):
        stop_processes(owned)


atexit.register(cleanup_all_owned)


def _proc_entries():
    """Return list of (pid, ppid, cmdline_str) for processes belonging to this user."""
    uid = os.geteuid()
    entries = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            if entry.stat().st_uid != uid:
                continue
            stat_text = (entry / 'stat').read_text(errors='ignore')
            rparen = stat_text.rfind(')')
            if rparen < 0:
                continue
            ppid = int(stat_text[rparen + 2:].split()[1])
            cmdline = (entry / 'cmdline').read_bytes().replace(b'\x00', b' ').decode('utf-8', errors='ignore')
            if cmdline:
                entries.append((pid, ppid, cmdline))
        except OSError:
            continue
    return entries


def _descendant_pids(root_pid, entries):
    children = {}
    for pid, ppid, _ in entries:
        children.setdefault(ppid, []).append(pid)
    result = []
    stack = [root_pid]
    seen = {root_pid}
    while stack:
        current = stack.pop()
        for child in children.get(current, ()):
            if child not in seen:
                seen.add(child)
                result.append(child)
                stack.append(child)
    return result


def _kill_pids(pids):
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        alive = []
        for pid in pids:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except ProcessLookupError:
                pass
        if not alive:
            return
        time.sleep(0.05)
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def _stop_stale_target_processes(target, port=None, instance=None):
    """Terminate leftover MavPlanner-spawned processes for ``target``/``port`` before relaunching."""
    prefix = '/' + target.strip('/') if target.strip('/') else '/mavros'
    node_suffix = re.sub(r'[^0-9A-Za-z_]', '_', target.strip('/')) or 'mavros'
    entries = _proc_entries()
    matched = set()
    for pid, _, cmd in entries:
        is_mavros = (f'namespace:={target}' in cmd or f'__ns:={prefix}' in cmd)
        is_terrain = f'__node:=terrain_server_{node_suffix}' in cmd
        is_sitl_proc = False
        if port is not None:
            is_sitl_proc = (
                f'udp://:{port}@' in cmd or
                f'udp:127.0.0.1:{port}' in cmd or
                ('sim_vehicle.py' in cmd and f' -I {instance} ' in cmd and 'mavplanner-sitl-' in cmd) or
                ('arducopter' in cmd and f'-I{instance}' in cmd and '--sim-address=127.0.0.1' in cmd)
            )
        if is_mavros or is_terrain or is_sitl_proc:
            matched.add(pid)
            matched.update(_descendant_pids(pid, entries))
    if matched:
        _kill_pids(sorted(matched, reverse=True))


def launch_connection(values, owned, instance=1):
    """Start the processes a connection needs. Returns (namespace, sim_dir or None).

    ``instance`` 1 is the main vehicle. Added SITL drones use 2, 3, ... so each gets its own
    SITL instance, MAVProxy output port, working directory and MAVROS namespace.
    """
    selected = values['selected']
    target = target_namespace(values, instance)
    sim_dir = None
    if selected in (PHYSICAL, SITL):
        _register_owned(owned)
        prefix = '/' + target.strip('/')
        if not prefix.strip('/'):
            prefix = '/mavros'
        _stop_stale_target_processes(
            target,
            port=sitl_port(instance) if selected == SITL else None,
            instance=instance if selected == SITL else None,
        )
    sysid = int(values.get('system', 1 if instance == 1 else instance))
    if selected == PHYSICAL:
        device = values['serial']
        if device == 'auto':
            device = auto_serial_device(detected_serial_ports())
        elif device == 'manual':
            device = values['device']
        if not device:
            raise ValueError('Select a serial device or enter a manual path.')
        command = ['ros2', 'launch', 'mavros', 'apm.launch',
                   'namespace:=' + target, 'fcu_url:=' + device + ':' + str(values['baud']),
                   'tgt_system:=' + str(sysid), 'respawn_mavros:=true']
        owned.append(subprocess.Popen(command, start_new_session=True))
    elif selected == SITL:
        port = sitl_port(instance)
        if instance >= 2 and port == sitl_port(1):
            raise ValueError(
                f'SITL port {port} conflicts with MAVPLANNER_SITL_MAVROS_PORT. '
                'Set MAVPLANNER_SITL_MAVROS_PORT to a different port.')
        sim_dir = tempfile.TemporaryDirectory(prefix='mavplanner-sitl-')
        ardupilot_root = Path(os.environ.get('MAVPLANNER_ARDUPILOT_DIR', str(Path.home() / 'ardupilot')))
        sim_vehicle = ardupilot_root / 'Tools' / 'autotest' / 'sim_vehicle.py'
        if not sim_vehicle.is_file():
            sim_dir.cleanup()
            raise RuntimeError('ArduPilot SITL not found. Set MAVPLANNER_ARDUPILOT_DIR '
                               'to the ArduPilot checkout.')
        # MAVProxy forwards its output to MAVROS; MavPlanner itself only talks to MAVROS.
        # Pass --sysid and tgt_system so every vehicle has a distinct MAVLink identity,
        # and use udp://:<port>@ so MAVROS replies to MAVProxy's sender port instead of
        # looping packets back onto its own local bind port.
        mavros_port = str(port)
        command = [sys.executable, str(sim_vehicle), '-v', 'ArduCopter', '-f', 'quad',
                   '-I', str(instance), '--sysid', str(sysid), '--no-rebuild']
        if instance == 1:
            command += ['--map', '--console']
        command += ['--out=udp:127.0.0.1:' + mavros_port, '--use-dir', sim_dir.name,
                    '--custom-location',
                    f"{values['latitude']},{values['longitude']},{values['altitude']},{values['heading']}"]
        try:
            owned.append(subprocess.Popen(command, cwd=str(ardupilot_root), start_new_session=True))
            owned.append(subprocess.Popen(['ros2', 'launch', 'mavros', 'apm.launch',
                                           'namespace:=' + target,
                                           'fcu_url:=udp://:' + mavros_port + '@',
                                           'tgt_system:=' + str(sysid),
                                           'respawn_mavros:=true'],
                                          start_new_session=True))
        except Exception:
            stop_processes(owned)
            sim_dir.cleanup()
            raise
    if selected in (PHYSICAL, SITL):
        node_suffix = re.sub(r'[^0-9A-Za-z_]', '_', target.strip('/')) or 'mavros'
        terrain_command = ['ros2', 'run', 'mavros_extras', 'terrain_server',
                           '--ros-args', '-r', f'__node:=terrain_server_{node_suffix}',
                           '-p', 'auto_download:=true']
        for suffix in ('request', 'data', 'check'):
            terrain_command += ['-r', f'mavros/terrain/{suffix}:={prefix}/terrain/{suffix}']
        try:
            owned.append(subprocess.Popen(terrain_command, start_new_session=True))
        except Exception:
            stop_processes(owned)
            if sim_dir:
                sim_dir.cleanup()
            raise
    return target, sim_dir


def stop_processes(owned):
    entries = _proc_entries() if owned else []
    extra_pids = []
    for process in owned:
        if process.poll() is None:
            extra_pids.extend(_descendant_pids(process.pid, entries))
    for process in reversed(owned):
        if process.poll() is None:
            try:
                os.killpg(process.pid, 15)
                process.wait(timeout=2)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                if process.poll() is None:
                    try:
                        os.killpg(process.pid, 9)
                        process.wait(timeout=2)
                    except ProcessLookupError:
                        pass
    if extra_pids:
        _kill_pids(extra_pids)
    owned.clear()
