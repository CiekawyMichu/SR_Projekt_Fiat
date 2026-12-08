import math
import struct
import unittest
from pathlib import Path
from protocol import *


def manual_state():
    return {**{k: False for k in LAMPS if k not in DERIVED},
            'Speed': 100, 'RPM': 3000, 'Fuel': 50, 'Throttle': 25,
            'CoolantTemp': 90, 'OilTemp': -10}


def sample_packet(active=0, speed=25, gear=2):
    return OUTGAUGE.pack(0, b'beam', 0, gear, 0, speed, 3000, 0, 90, .5, 0, 100,
                         0x7ff, active, .25, 0, 0, b'', b'')


class ProtocolTests(unittest.TestCase):
    def test_decode(self):
        packet = sample_packet((1 << 5) | (1 << 6) | (1 << 8), gear=0)
        self.assertEqual(len(packet), 92)
        for p in (packet, packet + struct.pack('<i', 123)):
            live, available = decode_outgauge(p)
            self.assertEqual(live['Speed'], 90)
            self.assertEqual(live['Fuel'], 50)
            self.assertEqual(live['OilTemp'], 100)
            self.assertTrue(live['Hazards'] and live['OilWarning'] and live['Reverse'])
            self.assertFalse(live['BatteryWarning'])
            self.assertEqual(available, 0x7ff)

    def test_invalid(self):
        for p in (b'', sample_packet() + b'X', sample_packet(speed=math.nan),
                  sample_packet()[:4] + b'xxxx' + sample_packet()[8:]):
            with self.assertRaises(ValueError): decode_outgauge(p)

    def test_manual_hazards(self):
        m = manual_state(); m['Hazards'] = True
        on = make_state(m, flash_phase=True); off = make_state(m, flash_phase=False)
        for k in ('LeftIndicator', 'RightIndicator', 'Indicator', 'Hazards'):
            self.assertTrue(on[k]); self.assertFalse(off[k])

    def test_live_override(self):
        m = manual_state(); m['AC'] = True; m['Hazards'] = True
        live, _ = decode_outgauge(sample_packet(1 << 5))
        state = make_state(m, live, False)
        self.assertTrue(state['LeftIndicator'] and state['Indicator'] and state['AC'])
        self.assertFalse(state['RightIndicator'] or state['Hazards'])

    def test_default_frames(self):
        m = manual_state(); m.update(LeftIndicator=True, OilWarning=True, Choke=True)
        frames = default_frames(make_state(m))
        self.assertEqual([f.identifier for f in frames], [0x100, 0x101, 0x102])
        self.assertEqual(frames[0].data.hex(), 'e803b80bf401fa00')
        self.assertEqual(frames[1].data.hex(), '84039cff')
        self.assertEqual(frames[2].data.hex(), '45200000')
        self.assertEqual(frames[0].serial_line(), b'100#E803B80BF401FA00\n')

    def test_dbc_matches_generator(self):
        self.assertEqual(Path(__file__).with_name('fiat125p.dbc').read_text(encoding='ascii'), dbc_text())

    def test_cantools_when_installed(self):
        try: import cantools
        except ImportError: self.skipTest('cantools not installed')
        m = manual_state(); m.update(LeftIndicator=True, LowBeam=True, Spare4=True)
        state = make_state(m)
        self.assertEqual(DbcEncoder(Path(__file__).with_name('fiat125p.dbc'))(state), default_frames(state))

if __name__ == '__main__': unittest.main()
