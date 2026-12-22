"""Tests that run without hardware: python -m unittest discover -s tests"""

import ctypes
import unittest

import decimctl
from decimctl import protocol


class FakeDevice(decimctl.Device):
    """A Device with its memory in a bytearray instead of on USB."""

    def __init__(self, serial):
        self._opened = False
        self.log_file = None
        self._serial = ctypes.create_string_buffer(serial, 128)
        self.memory = bytearray(0x200)
        self.memory[:2] = protocol.MAGIC
        self.writes = []

    def fpga_read_bytes(self, start, length):
        return bytes(self.memory[start:start+length])

    def fpga_write_bytes(self, register, value):
        self.writes.append((register, bytes(value)))
        self.memory[register:register+len(value)] = value


class NibbleChip:
    """Pin level model of the FTDI chip and the device on the four bit bus."""

    DATA = (0x40, 0x08, 0x01, 0x10)

    def __init__(self):
        self.memory = bytearray(0x200)
        self.mask = 0
        self.echo = bytearray()
        self.strobe = 0
        self.nibbles = []
        self.output = None
        self.driven = 0

    def ftdi_set_bitmode(self, mask, mode):
        self.mask = mask

    def clock(self, data):
        for b in data:
            outputs_data = self.mask & 0x59 == 0x59
            if self.mask & 0x04 and b & 0x04:
                self._end_of_frame()
            rising = b & 0x02 and not self.strobe
            self.strobe = b & 0x02
            if rising and self.mask & 0x02:
                if outputs_data:
                    self.nibbles.append(sum(
                        8 >> i for i, pin in enumerate(self.DATA) if b & pin))
                elif self.output:
                    nibble = self.output.pop(0)
                    self.driven = sum(
                        pin for i, pin in enumerate(self.DATA)
                        if nibble & (8 >> i))
            if not outputs_data and len(self.nibbles) == 8 and self.output is None:
                address = self._bytes(self.nibbles)
                assert address[0] & 0x80, 'expected a read'
                start = int.from_bytes(address, 'big') & 0x7fffffff
                self.output = [n for v in self.memory[start:]
                               for n in (v >> 4, v & 0xf)]
            self.echo.append(b & self.mask | self.driven & ~self.mask & 0xff)

    @staticmethod
    def _bytes(nibbles):
        return bytes(nibbles[i] << 4 | nibbles[i+1]
                     for i in range(0, len(nibbles), 2))

    def _end_of_frame(self):
        data = self._bytes(self.nibbles)
        if data and not data[0] & 0x80:
            start = int.from_bytes(data[:4], 'big')
            self.memory[start:start+len(data)-4] = data[4:]
        self.nibbles = []
        self.output = None
        self.driven = 0


class NibbleDevice(decimctl.Device):
    ftdi_fn = property(lambda self: self.chip)

    def __init__(self, serial=b'KPB00000'):
        self._opened = False
        self.log_file = None
        self._serial = ctypes.create_string_buffer(serial, 128)
        self.chip = NibbleChip()

    def write(self, data):
        self.chip.clock(data)

    def read(self, length):
        # Short reads, as libftdi is allowed to return.
        out = bytes(self.chip.echo[:min(length, 7)])
        del self.chip.echo[:len(out)]
        return out

    def flush(self):
        self.chip.echo.clear()


class LayoutTest(unittest.TestCase):
    """Offsets must not depend on the Python version or platform."""

    def check(self, cls, size, offsets):
        self.assertEqual(ctypes.sizeof(cls), size)
        for name, offset in offsets.items():
            self.assertEqual(getattr(cls, name).offset, offset, name)

    def test_cpa(self):
        self.check(protocol.CPA_Registers, 0xd0, {
            'DUC_TH1': 0x27, 'DUC_HF': 0x2a, 'Loop_Enable': 0x2b,
            'HO_Type': 0x30, 'SO_Source': 0x31, 'DUC_Ref': 0x33,
            'OSINFormatEnable': 0x40, 'SA_XStart': 0x51, 'AM_Margin': 0x63,
            'TPG_Pattern': 0x81, 'HO_Test_Audio': 0x83, 'UMD_Text': 0xc0})

    def test_kpa_and_hxv2(self):
        for cls in (protocol.KPA_Registers, protocol.HXV2_Registers):
            self.check(cls, 0xd0, {
                'DUCFormat': 0x22, 'DUC_MOT_DET_LEVEL': 0x27,
                'HO_Type': 0x30, 'SO_Source': 0x31, 'LCDOffTime': 0x35,
                'SDI_Pair7': 0x3d, 'UMDEnable': 0x45,
                'TPG_Pattern': 0x81, 'UMD_Text': 0xc0})

    def test_vfa(self):
        for cls in (protocol.VFA_Registers, protocol.VFAWide_Registers):
            self.check(cls, 512, {
                'HO1_Type': 0x20, 'HO_Type': 0x30, 'NumWindows': 0x35,
                'SA_Colour': 0x66, 'TallyTransparency': 0x6f,
                'AM_YellowStart': 0x7e, 'W1_SA_XStart': 0x80,
                'W16_ST_YEnd': 0xff, 'UMD_W1': 0x100})


class WriteTest(unittest.TestCase):
    def write(self, serial, name, value, preset=()):
        d = FakeDevice(serial)
        for address, byte in preset:
            d.memory[address] = byte
        setattr(d.registers, name, value)
        return d.writes

    def test_original_hx(self):
        self.assertEqual(self.write(b'CLA00000', 'SO_Source', 1),
                         [(0x31, b'\x01')])
        self.assertEqual(self.write(b'CLA00000', 'DUC_TH1', 0x2ff),
                         [(0x27, b'\x02\xff')])

    def test_graticule_keeps_enable_bit(self):
        self.assertEqual(
            self.write(b'CPA00000', 'SA_Colour',
                       protocol.Palette.RED_TRANSPARENT_50, [(0x50, 0x01)]),
            [(0x50, bytes([12 << 1 | 1]))])

    def test_hxv2(self):
        self.assertEqual(self.write(b'CLD00000', 'UMD_Text', b'CAM 1'),
                         [(0xc0, b'CAM 1'.ljust(16, b'\0'))])
        self.assertEqual(self.write(b'CLE00000', 'Overlay', 3),
                         [(0x34, b'\x03')])

    def test_meters(self):
        # One byte per window on the 6 window models, two windows elsewhere.
        self.assertEqual(self.write(b'VFA00000', 'AM_W3_Left', 4, [(0x72, 0x30)]),
                         [(0x72, b'\x34')])
        self.assertEqual(self.write(b'VPA00000', 'AM_W3_Left', 2, [(0x71, 0x90)]),
                         [(0x71, b'\x92')])
        self.assertEqual(self.write(b'MQD00000', 'AM_W2_Right', 1),
                         [(0x70, b'\x40')])

    def test_window_bits(self):
        self.assertEqual(self.write(b'VPA00000', 'SA_W9_Enable', 1, [(0x6a, 0x80)]),
                         [(0x6a, b'\x81')])
        self.assertEqual(self.write(b'MQC00000', 'FlipV_W2', 1),
                         [(0x0c, b'\x02')])


class StatusTest(unittest.TestCase):
    def test_sd_pal(self):
        self.assertEqual(protocol.CPA_CalcFormatString(1, 0, 0, 2, 0),
                         'SD 720x576i50')

    def test_multiviewer_window(self):
        d = FakeDevice(b'VPA00000')
        d.memory[0x10 + 30:0x10 + 32] = b'\x85\x06'
        self.assertEqual(d.registers.input_status(16), 'HD 1920x1080i59.94')
        self.assertEqual(d.registers.input_status(1), 'Unlocked')
        self.assertEqual(d.window_count, 16)

    def test_hxv2(self):
        d = FakeDevice(b'CLD00000')
        d.memory[0x10:0x14] = bytes([0x05, 0x10 | 5 << 1, 203, 0x10 | 3 << 1])
        reg = d.registers
        self.assertEqual(reg.Input1Status, 'HD 1920x1080i59.94')
        self.assertEqual(reg.Input2Status, '2048x1152p49.98')
        self.assertFalse(hasattr(reg, 'Input3Status'))
        str(reg)

    def test_vesa_table_size(self):
        self.assertEqual(len(protocol._HXV2_VESA_CODES), 204)


class DeviceTest(unittest.TestCase):
    def test_every_prefix_has_registers(self):
        for serial_3, kind in decimctl._SERIAL_PREFIX_TO_TYPE.items():
            if kind & (decimctl.DeviceType.CPA | decimctl.DeviceType.VFA
                       | decimctl.DeviceType.KPA):
                str(FakeDevice(serial_3 + b'00000').registers)

    def test_expected_firmware(self):
        self.assertEqual(decimctl.expected_firmware(b'CLA00000'), (1, 7))
        self.assertEqual(decimctl.expected_firmware(b'CLD00000'), (2, 0))
        self.assertIsNone(decimctl.expected_firmware(b'ZZZ00000'))


class NibbleBusTest(unittest.TestCase):
    def test_read(self):
        d = NibbleDevice()
        d.chip.memory[:] = bytes(range(256)) * 2
        self.assertEqual(d.raw_registers, bytes(range(256)) * 2)

    def test_write_then_read(self):
        d = NibbleDevice(b'CLF00000')
        d.fpga_write_bytes(0x27, b'\x02\xff')
        d.fpga_write_bytes(0x31, b'\x01')
        self.assertEqual(d.chip.memory[0x27:0x29], b'\x02\xff')
        self.assertEqual(d.fpga_read_bytes(0x31, 1), b'\x01')


if __name__ == '__main__':
    unittest.main()
