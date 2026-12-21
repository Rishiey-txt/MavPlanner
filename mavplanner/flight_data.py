"""Transport independent flight estimates and serial device discovery."""
from math import isfinite
from pathlib import Path
from serial.tools import list_ports


def battery_needed(remaining_seconds, percentage, current, capacity, samples):
    """Estimated percentage consumed before mission completion, or None."""
    if (remaining_seconds is None or not isfinite(remaining_seconds) or remaining_seconds < 0 or
            percentage is None or not isfinite(percentage) or not 0 <= percentage <= 1):
        return None
    if (capacity is not None and isfinite(capacity) and capacity > 0 and
            current is not None and isfinite(current) and current < -0.1):
        return -current * remaining_seconds / (capacity * 3600) * 100
    if len(samples) < 2:
        return None
    first, last = samples[0], samples[-1]
    elapsed = last[0] - first[0]
    consumed = first[1] - last[1]
    if elapsed < 30 or consumed < 0.005:
        return None
    return consumed / elapsed * remaining_seconds * 100


def detected_serial_ports(ports=None):
    """Return device paths and readable labels for USB serial adapters."""
    ports = list_ports.comports() if ports is None else ports
    result = []
    for port in ports:
        device = port.device
        if port.vid is None and not Path(device).name.startswith(('ttyACM', 'ttyUSB')):
            continue
        description = port.description if port.description and port.description != 'n/a' else 'USB serial device'
        result.append((device, f'{device} — {description}'))
    return sorted(result)


def auto_serial_device(ports):
    """Select only when a single plausible serial device exists."""
    return ports[0][0] if len(ports) == 1 else None


def terrain_altitude(height, received_at, now, max_age=5):
    if (height is None or not isfinite(height) or height < 0 or
            received_at <= 0 or now - received_at > max_age):
        return None
    return height
