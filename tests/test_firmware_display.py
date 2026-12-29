import unittest
from types import SimpleNamespace

import decimctl
from decimctl import protocol


class FirmwareDisplayTest(unittest.TestCase):
    def test_stock_display_uses_high_bytes(self):
        raw = bytearray(512)
        raw[:6] = bytes.fromhex("47 57 a1 02 b2 13")
        for layout in (protocol.CPA_Registers, protocol.KPA_Registers, protocol.VFA_Registers):
            registers = layout.from_buffer_copy(raw)
            device = SimpleNamespace(desc=b"test", serial=b"TEST", device_type=None)
            self.assertEqual(decimctl.status_snapshot(device, registers)["firmware_version"], "2.19")
