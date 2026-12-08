"""OutGauge decoder and provisional Fiat 125p classic CAN protocol."""
from dataclasses import dataclass
import math
import struct
from pathlib import Path

OUTGAUGE = struct.Struct('<I4sHBB7fII3f16s16s')
# Default physical ranges, used by the manual UI and encoder.
GAUGES = {
    'Speed': ('Speed', 'km/h', 0, 400, 0.1),
    'RPM': ('Engine speed', 'rpm', 0, 15000, 1),
    'Fuel': ('Fuel', '%', 0, 100, 0.1),
    'Throttle': ('Throttle', '%', 0, 100, 0.1),
    'CoolantTemp': ('Coolant / engine temp', '°C', -50, 250, 0.1),
    'OilTemp': ('Oil temperature', '°C', -50, 250, 0.1),
}
# Ordered by bit index in 0x102. All signals active high.
LAMPS = {
    'LeftIndicator': 'Left indicator', 'RightIndicator': 'Right indicator',
    'Indicator': 'Common indicator (OR)', 'Hazards': 'Hazards (flash phase)',
    'ParkingBrake': 'Parking brake', 'HighBeam': 'High beams',
    'OilWarning': 'Oil pressure warning', 'BatteryWarning': 'Battery warning',
    'AC': 'A/C', 'SeatbeltWarning': 'Seatbelt warning',
    'LowBeam': 'Low beams', 'FrontFog': 'Front fog lights',
    'RearFog': 'Rear fog lights', 'Choke': 'Choke / ssanie',
    'PositionLights': 'Position / parking lights', 'LightsOn': 'Lights on (OR)',
    'LowFuel': 'Low fuel warning', 'BrakeFluidWarning': 'Brake fluid warning',
    'RearWindowHeater': 'Rear window heater', 'CheckEngine': 'Check engine',
    'Reverse': 'Reverse lamp', 'Spare1': 'Spare 1', 'Spare2': 'Spare 2',
    'Spare3': 'Spare 3', 'Spare4': 'Spare 4',
}
OUTGAUGE_BITS = {'HighBeam': 1, 'ParkingBrake': 2, 'LeftIndicator': 5,
                 'RightIndicator': 6, 'OilWarning': 8, 'BatteryWarning': 9}
DERIVED = {'Indicator', 'LightsOn'}
LIVE_LAMPS = set(OUTGAUGE_BITS) | {'Hazards', 'Reverse'}
MANUAL_LAMPS = set(LAMPS) - DERIVED
KNOWN = set(GAUGES) | set(LAMPS)


def clamp(value, low, high):
    return min(high, max(low, value))


def decode_outgauge(packet):
    """Return physical values and instantaneous lamp states, or raise ValueError."""
    if len(packet) not in (92, 96):
        raise ValueError(f'Unexpected OutGauge length: {len(packet)}')
    fields = OUTGAUGE.unpack_from(packet)
    if fields[1] != b'beam':
        raise ValueError('Not a BeamNG OutGauge packet')
    speed, rpm, _, coolant, fuel, _, oil = fields[5:12]
    available, active, throttle = fields[12:15]
    numbers = (speed, rpm, coolant, fuel, oil, throttle)
    if not all(math.isfinite(x) for x in numbers):
        raise ValueError('Non-finite telemetry')
    values = dict(Speed=abs(speed)*3.6, RPM=rpm, Fuel=fuel*100,
                  Throttle=throttle*100, CoolantTemp=coolant, OilTemp=oil)
    for key, (_, _, low, high, _) in GAUGES.items():
        values[key] = clamp(values[key], low, high)
    for name, bit in OUTGAUGE_BITS.items():
        values[name] = bool(active & (1 << bit))
    values['Hazards'] = values['LeftIndicator'] and values['RightIndicator']
    values['Reverse'] = fields[3] == 0
    return values, available


def make_state(manual, live=None, flash_phase=True):
    """Merge manual-only controls with live values; calculate physical lamps."""
    state = dict(manual)
    if live is None:
        hazard = bool(state['Hazards'])
        state['LeftIndicator'] = (hazard or bool(state['LeftIndicator'])) and flash_phase
        state['RightIndicator'] = (hazard or bool(state['RightIndicator'])) and flash_phase
        state['Hazards'] = hazard and flash_phase
    else:
        state.update(live)  # OutGauge indicators already blink; do not re-time them.
    state['Indicator'] = bool(state['LeftIndicator'] or state['RightIndicator'])
    state['LightsOn'] = bool(state['LowBeam'] or state['HighBeam'] or state['PositionLights'])
    return state


@dataclass(frozen=True)
class Frame:
    identifier: int
    data: bytes

    def serial_line(self):
        return f'{self.identifier:03X}#{self.data.hex().upper()}\n'.encode('ascii')


def default_frames(state):
    """Exact little-endian layout described by fiat125p.dbc; no dependencies."""
    return [
        Frame(0x100, struct.pack('<4H', round(state['Speed']*10), round(state['RPM']),
                                 round(state['Fuel']*10), round(state['Throttle']*10))),
        Frame(0x101, struct.pack('<2h', round(state['CoolantTemp']*10), round(state['OilTemp']*10))),
        Frame(0x102, struct.pack('<I', sum(int(bool(state[k])) << i for i, k in enumerate(LAMPS)))),
    ]


class DbcEncoder:
    """Use any non-multiplexed classic standard-ID DBC with known signal names."""
    def __init__(self, path):
        import cantools
        self.db = cantools.database.load_file(str(path), strict=True)
        if not self.db.messages:
            raise ValueError('DBC contains no messages')
        ids = set()
        for msg in self.db.messages:
            if (msg.is_extended_frame or msg.is_fd or not 0 <= msg.frame_id <= 0x7ff
                    or not 1 <= msg.length <= 8 or msg.is_multiplexed()
                    or getattr(msg, 'is_container', False) or not msg.signals):
                raise ValueError(f'{msg.name}: use ordinary 11-bit classic CAN frames, 1–8 bytes')
            if msg.frame_id in ids:
                raise ValueError(f'Duplicate CAN ID {msg.frame_id:#x}')
            ids.add(msg.frame_id)
            unknown = {s.name for s in msg.signals} - KNOWN
            if unknown:
                raise ValueError(f'{msg.name}: unknown signals: {", ".join(sorted(unknown))}')

    def __call__(self, state):
        return [Frame(m.frame_id, m.encode({s.name: state[s.name] for s in m.signals}, strict=True))
                for m in self.db.messages]


def dbc_text():
    lines = ['VERSION "1.0"', '', 'NS_ :', '', 'BS_:', '', 'BU_: Bridge Controller', '',
             'BO_ 256 Gauges: 8 Bridge']
    for i, key in enumerate(('Speed', 'RPM', 'Fuel', 'Throttle')):
        _, unit, low, high, scale = GAUGES[key]
        lines.append(f' SG_ {key} : {i*16}|16@1+ ({scale},0) [{low}|{high}] "{unit}" Controller')
    lines += ['', 'BO_ 257 Temperatures: 4 Bridge']
    for i, key in enumerate(('CoolantTemp', 'OilTemp')):
        _, _, low, high, scale = GAUGES[key]
        lines.append(f' SG_ {key} : {i*16}|16@1- ({scale},0) [{low}|{high}] "degC" Controller')
    lines += ['', 'BO_ 258 DashboardLamps: 4 Bridge']
    for i, key in enumerate(LAMPS):
        lines.append(f' SG_ {key} : {i}|1@1+ (1,0) [0|1] "" Controller')
    lines += ['', 'CM_ SG_ 258 Indicator "LeftIndicator OR RightIndicator";',
              'CM_ SG_ 258 Hazards "Instantaneous hazard flash phase; inferred from both indicators in live mode";',
              'CM_ SG_ 258 LightsOn "LowBeam OR HighBeam OR PositionLights";', '']
    return '\n'.join(lines)


if __name__ == '__main__':
    Path(__file__).with_name('fiat125p.dbc').write_text(dbc_text(), encoding='ascii')
