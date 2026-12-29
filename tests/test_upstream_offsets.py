"""Offline regression tests for shared register offsets and status decoding.

Offset-check and fake-device approach adapted from huntson's decimctl PR #6,
commit 74f19ffc88afb7e03b652e383a23843d763dbf63 (Apache-2.0).
Expected structure lengths/fields reflect this deliberately narrower series.
"""
import ctypes
import unittest

import decimctl
from decimctl import protocol


class FakeDevice(decimctl.Device):
    def __init__(self, serial):
        self._opened = False
        self.log_file = None
        self._serial = ctypes.create_string_buffer(serial, 128)
        self.memory = bytearray(0x200)
        self.memory[:2] = protocol.MAGIC
        self.writes = []

    def fpga_read_bytes(self, start, length):
        return bytes(self.memory[start:start + length])

    def fpga_write_bytes(self, register, value):
        self.writes.append((register, bytes(value)))
        self.memory[register:register + len(value)] = value


class LayoutTest(unittest.TestCase):
    def check(self, cls, size, offsets):
        self.assertEqual(ctypes.sizeof(cls), size, cls.__name__)
        for name, offset in offsets.items():
            self.assertEqual(getattr(cls, name).offset, offset, name)

    def test_legacy_cpa_and_lx(self):
        for cls in (protocol.CPA_Registers, protocol.CPA_LX_Registers):
            self.check(cls, 0x84, {
                'DUC_TH1': 0x27, 'DUC_HF': 0x2a, 'Loop_Enable': 0x2b,
                'HO_Type': 0x30, 'SO_Source': 0x31, 'DUC_Ref': 0x33,
                'OSINFormatEnable': 0x40, 'TPG_Pattern': 0x81,
                'HO_Test_Audio': 0x83,
            })

    def test_hx_v2(self):
        self.check(protocol.CPA_HX_V2_Registers, 0xd0, {
            'DUC_TH1': 0x27, 'DUC_HF': 0x2a, 'Loop_Enable': 0x2b,
            'HO_Type': 0x30, 'SO_Source': 0x31, 'DUC_Ref': 0x33,
            'AM_Margin': 0x63, 'TPG_Pattern': 0x81, 'UMD_Text': 0xc0,
        })

    def test_kpa(self):
        self.check(protocol.KPA_Registers, 0x40, {
            'DUCFormat': 0x22, 'DUC_MOT_DET_LEVEL': 0x27,
            'HO_Type': 0x30, 'SO_Source': 0x31, 'LCDOffTime': 0x35,
            'SDI_Pair7': 0x3d,
        })

    def test_vfa(self):
        self.check(protocol.VFA_Registers, 0x200, {
            'HO1_Type': 0x20, 'HO_Type': 0x30, 'NumWindows': 0x35,
            'TallyTransparency': 0x6f, 'UMD_W1': 0x100,
        })


class LegacyWireTest(unittest.TestCase):
    def test_original_hx_writes(self):
        d = FakeDevice(b'CLA00000')
        d.registers.SO_Source = 1
        d.registers.DUC_TH1 = 0x2ff
        self.assertEqual(d.writes, [(0x31, b'\x01'), (0x27, b'\x02\xff')])

    def test_kpa_motion_preserves_reserved_upper_six_bits(self):
        d = FakeDevice(b'KPA00000')
        d.memory[0x26:0x2a] = b'\x55\xfc\x00\xaa'
        self.assertEqual(d.set_12g_cross_control('DUC_MOT_DET_LEVEL', 0x3ff), 0x3ff)
        self.assertEqual(d.memory[0x26:0x2a], b'\x55\xff\xff\xaa')
        self.assertEqual(d.writes, [(0x27, b'\xff\xff')])


class StatusTest(unittest.TestCase):
    def test_sd_pal(self):
        self.assertEqual(protocol.CPA_CalcFormatString(1, 0, 0, 2, 0),
                         'SD 720x576i50')

    def test_ed_ntsc_label(self):
        self.assertEqual(protocol.CPA_CalcFormatString(1, 1, 0, 0, 0),
                         'ED 720x480p59.94')

    def test_unknown_vesa(self):
        self.assertEqual(protocol.KPA_CalcFormatString(
            1, protocol.KPAInputStandard.VESA, 0, 0, 0x1ff), 'Unknown')

    def test_fractional_2k_label(self):
        self.assertEqual(protocol.KPA_CalcFormatString(
            1, protocol.KPAInputStandard.THREEG_SDI, 1, 0, 0x29),
            '3G-A 2048x1080p59.94')
