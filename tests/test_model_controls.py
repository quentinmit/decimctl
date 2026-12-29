import unittest

from decimctl import Device, DeviceType
from decimctl.protocol import KPAOutputImageAspect, KPA_Registers, VFA_Registers


class FakeDevice:
    set_12g_cross_control = Device.set_12g_cross_control
    set_dmon_quad_control = Device.set_dmon_quad_control
    _set_whitelisted_register = Device._set_whitelisted_register

    def __init__(self, device_type, register_type):
        self.device_type = device_type
        self.register_type = register_type
        self.raw = bytearray(0x200)
        self.raw[:2] = b"GW"
        self.writes = []

    def _registers(self, register_type):
        registers = register_type.from_buffer_copy(self.raw)
        registers._device = self
        return registers

    @property
    def KPA(self):
        return self._registers(KPA_Registers)

    @property
    def VFA(self):
        return self._registers(VFA_Registers)

    def fpga_write_bytes(self, offset, value):
        self.writes.append((offset, value))
        self.raw[offset:offset + len(value)] = value


class ModelControlTests(unittest.TestCase):
    def test_cross_whitelisted_controls_accept_valid_values_and_read_back(self):
        device = FakeDevice(DeviceType.KPA, KPA_Registers)
        enum_values = {
            "SO_Source": 2, "HO_Source": 1, "DUC_Source": 1, "DUC_Ref": 3,
            "DUCFormat": 24, "Genlock": 1, "HO_Type": 1, "DUC_HF": 7,
            "Aspect_SD_Input": 2, "Aspect_SD_Output": 1,
            "Aspect_Image_Input": 3, "Aspect_Image_Output": 5,
            "SI_CS_UD": 1, "SI_CS_3G": 1, "HI_CS_VESA": 2,
            "HI_CS_UD": 1, "HI_CS_3G": 1,
            "LCDOffTime": 7, "ReturnToStatusTime": 6,
            **{f"HDMI_Pair{pair}": pair % 8 for pair in range(1, 5)},
            **{f"SDI_Pair{pair}": pair % 8 for pair in range(1, 9)},
        }
        boolean_fields = (
            "PSFINEnable", "Loop_Enable", "OUT_3G_B", "AutoSave",
            "DUC_H_FLIP_EN", "DUC_V_FLIP_EN", "SI_CS_UD_Always", "SI_CS_3G_Always",
            "HI_CS_VESA_Always", "HI_CS_UD_Always", "HI_CS_3G_Always",
            "HO_YCbCr_Full", "HO_RGB_Full",
        )

        for field, value in enum_values.items():
            with self.subTest(field=field):
                self.assertEqual(device.set_12g_cross_control(field, value), value)
                self.assertEqual(int(getattr(device.KPA, field)), value)
        for field in boolean_fields:
            with self.subTest(field=field):
                self.assertEqual(device.set_12g_cross_control(field, 1), 1)
                self.assertEqual(int(getattr(device.KPA, field)), 1)
        self.assertEqual(device.set_12g_cross_control("DUC_MOT_DET_LEVEL", 512), 512)
        self.assertEqual(int(device.KPA.DUC_MOT_DET_LEVEL), 512)
        self.assertEqual(len(enum_values) + len(boolean_fields) + 1, 45)

    def test_cross_wire_offsets_and_adjacent_bits(self):
        offsets = {"SO_Source": 0x31, "HO_Source": 0x32, "DUC_Source": 0x33,
                   "LCDOffTime": 0x35, "ReturnToStatusTime": 0x36,
                   "HDMI_Pair1": 0x38, "SDI_Pair1": 0x3a, "AutoSave": 0x2f,
                   "DUC_MOT_DET_LEVEL": 0x27}
        for field, offset in offsets.items():
            self.assertEqual(getattr(KPA_Registers, field).offset, offset, field)
        device = FakeDevice(DeviceType.KPA, KPA_Registers)
        device.raw[0x31] = 0xa0
        device.set_12g_cross_control("SO_Source", 2)
        self.assertEqual(device.raw[0x31], 0xa2)
        device.raw[0x27] = 0xfc
        device.set_12g_cross_control("DUC_MOT_DET_LEVEL", 512)
        self.assertEqual(device.raw[0x27:0x29], bytes((0xfe, 0x00)))

    def test_cross_route_write_and_readback(self):
        device = FakeDevice(DeviceType.KPA, KPA_Registers)
        self.assertEqual(device.set_12g_cross_control("SO_Source", 2), 2)
        self.assertEqual(int(device.KPA.SO_Source), 2)
        self.assertEqual(device.writes[-1][0], 0x31)

    def test_cross_output_aspect_includes_both_manual_choices_after_four_fill_modes(self):
        device = FakeDevice(DeviceType.KPA, KPA_Registers)
        self.assertEqual([int(value) for value in KPAOutputImageAspect], list(range(6)))
        self.assertEqual(device.set_12g_cross_control("Aspect_Image_Output", 4), 4)
        self.assertEqual(int(device.KPA.Aspect_Image_Output), 4)
        self.assertEqual(device.set_12g_cross_control("Aspect_Image_Output", 5), 5)
        self.assertEqual(int(device.KPA.Aspect_Image_Output), 5)
        with self.assertRaisesRegex(ValueError, "Aspect_Image_Output"):
            device.set_12g_cross_control("Aspect_Image_Output", 6)

    def test_cross_register_writes_reject_unknown_fields_and_invalid_codes(self):
        device = FakeDevice(DeviceType.KPA, KPA_Registers)
        with self.assertRaisesRegex(ValueError, "unsupported register control"):
            device.set_12g_cross_control("unknown20", 1)
        for field in ("NoSignalForeground", "NoSignalBackground", "TPG_EN", "TPG_Pattern",
                      "SDI_Test_Audio", "HDMI_Test_Audio"):
            with self.subTest(field=field):
                with self.assertRaisesRegex(ValueError, "unsupported register control"):
                    device.set_12g_cross_control(field, 1)
        with self.assertRaisesRegex(ValueError, "invalid Genlock"):
            device.set_12g_cross_control("Genlock", 3)
        with self.assertRaisesRegex(ValueError, "DUC_MOT_DET_LEVEL"):
            device.set_12g_cross_control("DUC_MOT_DET_LEVEL", 1024)
        self.assertEqual(device.writes, [])

    def test_cross_controls_are_model_gated(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        with self.assertRaisesRegex(ValueError, "require a 12G-CROSS"):
            device.set_12g_cross_control("SO_Source", 1)

    def test_dmon_window_source_and_umd_are_writable(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        self.assertEqual(device.set_dmon_quad_control("VS1", 3), 3)
        self.assertEqual(int(device.VFA.VS1), 3)
        self.assertEqual(device.set_dmon_quad_control("UMD_W1", "CAM A"), b"CAM A")
        self.assertEqual(bytes(device.VFA.UMD_W1).rstrip(b"\x00"), b"CAM A")

    def test_dmon_all_umd_action_updates_one_mask_and_preserves_other_window_bits(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x63] = 0xA5  # W5-W8 bits are preserved; W1-W4 begin mixed.
        self.assertEqual(device.set_dmon_quad_control("UMDs_All_Enable", 1), 1)
        self.assertEqual(device.raw[0x63], 0xAF)
        self.assertEqual(device.writes, [(0x63, b"\xAF")])

        device.writes.clear()
        self.assertEqual(device.set_dmon_quad_control("UMDs_All_Enable", 0), 0)
        self.assertEqual(device.raw[0x63], 0xA0)
        self.assertEqual(device.writes, [(0x63, b"\xA0")])

        device.writes.clear()
        for invalid in (2, -1, True):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, "UMDs_All_Enable"):
                    device.set_dmon_quad_control("UMDs_All_Enable", invalid)
        self.assertEqual(device.writes, [])

    def test_dmon_all_flip_actions_update_one_mask_and_preserve_other_bits(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        for field, offset, upper in (
            ("MV_HFlip_All_Enable", 0x0A, 0xA0),
            ("MV_VFlip_All_Enable", 0x0C, 0x50),
        ):
            with self.subTest(field=field):
                device.raw[offset] = upper | 0x05
                self.assertEqual(device.set_dmon_quad_control(field, 1), 1)
                self.assertEqual(device.raw[offset], upper | 0x0F)
                self.assertEqual(device.writes[-1], (offset, bytes((upper | 0x0F,))))
                self.assertEqual(device.set_dmon_quad_control(field, 0), 0)
                self.assertEqual(device.raw[offset], upper)
                self.assertEqual(device.writes[-1], (offset, bytes((upper,))))

    def test_dmon_all_flip_actions_reject_invalid_values_without_writes(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        for field in ("MV_HFlip_All_Enable", "MV_VFlip_All_Enable"):
            for invalid in (2, -1, True):
                with self.subTest(field=field, invalid=invalid):
                    with self.assertRaisesRegex(ValueError, field):
                        device.set_dmon_quad_control(field, invalid)
        self.assertEqual(device.writes, [])

    def test_all_mapped_dmon_controls_change_read_back_and_restore(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x0A] = 0xF0
        device.raw[0x0C] = 0xA0
        device.raw[0x70] = 0xA5
        device.raw[0x71] = 0x5A
        device.raw[0x7C] = 0xAB  # AM_Combination=1 while preserving neighbor bits.
        device.raw[0x7E] = 20
        device.raw[0x7F] = 40

        enum_fields = {
            "MVReference", "MVAudioSource", "OSAudioSourceIDEnable", "OSINFormatEnable",
            "UMDs_Justify", "LCDOffTime", "ReturnToStatusTime", "HO_Type",
        }
        range_fields = {
            "OutputSelect": 4, "MVFormat": 25, "NumWindows": 3, "MVLayout": 31,
            "Background": 7, "BorderColour": 7, "GPIConfig": 1, "ApplyTallyTo": 1,
            "DemoCycleType": 3, "DemoCycleTime": 255, "UMDForeground": 24,
            "UMDBackground": 24, "OSFormatForeground": 24, "OSFormatBackground": 24,
            "TallyTransparency": 2,
            **{f"UMDs_W{window}_TSL_Address": 127 for window in range(1, 5)},
            **{f"VS{window}": 3 for window in range(1, 5)},
        }
        boolean_fields = {
            "OutputMultiViewer", "FSScaled", "OUT_3G_B", "AutoSave",
            *(f"UMDs_W{window}_Enable" for window in range(1, 5)),
        }
        text_fields = {f"UMD_W{window}" for window in range(1, 5)}
        meter_fields = {
            f"AM_{side}{window}": (
                0x70 + (window - 1) // 2,
                ((window - 1) % 2) * 4 + (2 if side == "Right" else 0),
            )
            for window in range(1, 5) for side in ("Left", "Right")
        }
        flip_fields = {
            **{f"MV_HFlip{window}": (0x0A, 1 << (window - 1)) for window in range(1, 5)},
            **{f"MV_VFlip{window}": (0x0C, 1 << (window - 1)) for window in range(1, 5)},
        }
        fields = (enum_fields | set(range_fields) | boolean_fields | text_fields
                  | set(meter_fields) | set(flip_fields)
                  | {"AM_Combination", "AM_YellowStart", "AM_GreenStart"})
        self.assertEqual(len(fields), 62)

        for field in text_fields:
            offset = getattr(VFA_Registers, field).offset
            device.raw[offset:offset + 16] = b"BASE" + b" " * 12

        def read_value(field):
            registers = device.VFA
            raw = bytes(registers)
            if field == "AM_Combination":
                return (raw[0x7C] & 0x06) >> 1
            if field == "AM_YellowStart":
                return raw[0x7E] / 2
            if field == "AM_GreenStart":
                return raw[0x7F] / 2
            if field in meter_fields:
                offset, shift = meter_fields[field]
                return (raw[offset] >> shift) & 3
            if field in flip_fields:
                offset, mask = flip_fields[field]
                return int(bool(raw[offset] & mask))
            if field in text_fields:
                return bytes(getattr(registers, field)).decode("ascii").rstrip(" \x00")
            return int(getattr(registers, field))

        for field in sorted(fields):
            with self.subTest(field=field):
                baseline = read_value(field)
                if field in enum_fields or field in range_fields:
                    changed = 1 if baseline != 1 else 2
                elif field in boolean_fields or field in flip_fields:
                    changed = 0 if baseline else 1
                elif field in text_fields:
                    changed = "TEST"
                elif field == "AM_Combination":
                    changed = 2 if baseline == 1 else 1
                elif field in meter_fields:
                    changed = (baseline + 1) % 3
                else:
                    changed = baseline + 0.5 if baseline <= 127 else baseline - 0.5

                device.set_dmon_quad_control(field, changed)
                self.assertEqual(read_value(field), changed)
                device.set_dmon_quad_control(field, baseline)
                self.assertEqual(read_value(field), baseline)

        self.assertEqual(device.raw[0x0A], 0xF0)
        self.assertEqual(device.raw[0x0C], 0xA0)
        self.assertEqual(device.raw[0x70], 0xA5)
        self.assertEqual(device.raw[0x71], 0x5A)
        self.assertEqual(device.raw[0x7C], 0xAB)
        self.assertEqual(device.raw[0x7E], 20)
        self.assertEqual(device.raw[0x7F], 40)

    def test_dmon_text_and_register_controls_are_validated(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        with self.assertRaisesRegex(ValueError, "unsupported register control"):
            device.set_dmon_quad_control("unknown70", 0)
        with self.assertRaisesRegex(ValueError, "ASCII"):
            device.set_dmon_quad_control("UMD_W1", "café")
        with self.assertRaisesRegex(ValueError, "at most 16"):
            device.set_dmon_quad_control("UMD_W1", "12345678901234567")
        with self.assertRaisesRegex(ValueError, "invalid MVReference"):
            device.set_dmon_quad_control("MVReference", 2)
        self.assertEqual(device.writes, [])

    def test_unmapped_dmon_global_meter_controls_are_rejected_without_writes(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        before = bytes(device.raw)
        # UCP/manual labels exist for these functions, but no DMON-specific
        # register map has been established. Do not accept plausible field
        # names or infer mappings from the related HX product.
        for field in (
            "AM_Transparency", "AM_ShowScale", "AM_BarScale",
            "AM_BarBallistics", "AM_FloatBallistics", "AM_ReferenceLevel",
            "AM_All_Enable",
        ):
            with self.subTest(field=field):
                with self.assertRaisesRegex(ValueError, "unsupported register control"):
                    device.set_dmon_quad_control(field, 1)
        self.assertEqual(device.writes, [])
        self.assertEqual(bytes(device.raw), before)

    def test_dmon_ui_range_edges_reject_undefined_menu_codes(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        for field, value in (("OutputSelect", 5), ("MVFormat", 26), ("TallyTransparency", 3),
                             ("GPIConfig", 2), ("ApplyTallyTo", 2), ("DemoCycleType", 4),
                             ("UMDForeground", 25), ("VS1", 4), ("MVAudioSource", 4),
                             ("MVAudioSource", 5), ("MVReference", 3), ("MVReference", 5),
                             ("MVReference", 7)):
            with self.subTest(field=field):
                with self.assertRaises(ValueError):
                    device.set_dmon_quad_control(field, value)
        self.assertEqual(device.writes, [])

    def test_dmon_special_writes_reject_invalid_register_signature(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[:2] = b'XX'
        for field, value in (
            ('AM_Combination', 1), ('AM_Left1', 1), ('AM_YellowStart', 20.0),
            ('AM_GreenStart', 20.0), ('UMDs_All_Enable', 0),
            ('MV_HFlip_All_Enable', 0), ('MV_VFlip_All_Enable', 0),
            ('MV_HFlip1', 1), ('MV_VFlip3', 1),
        ):
            with self.subTest(field=field):
                with self.assertRaisesRegex(ValueError, 'signature'):
                    device.set_dmon_quad_control(field, value)
        self.assertEqual(device.writes, [])

    def test_dmon_group_disable_rejects_partial_readback(self):
        class PartialDevice(FakeDevice):
            def fpga_write_bytes(self, offset, value):
                super().fpga_write_bytes(offset, value)
                self.raw[offset] |= 1  # Simulate first affected bit failing to clear.

        for field, offset in (('UMDs_All_Enable', 0x63),
                              ('MV_HFlip_All_Enable', 0x0A),
                              ('MV_VFlip_All_Enable', 0x0C)):
            with self.subTest(field=field):
                device = PartialDevice(DeviceType.VFA_MQD, VFA_Registers)
                device.raw[offset] = 0x0F
                with self.assertRaisesRegex(RuntimeError, 'group state'):
                    device.set_dmon_quad_control(field, 0)

    def test_whitelisted_setter_rejects_invalid_readback_signature(self):
        class BrokenReadback(FakeDevice):
            def fpga_write_bytes(self, offset, value):
                super().fpga_write_bytes(offset, value)
                self.raw[:2] = b'XX'

        device = BrokenReadback(DeviceType.KPA, KPA_Registers)
        with self.assertRaisesRegex(RuntimeError, 'signature on readback'):
            device.set_12g_cross_control('SO_Source', 2)

    def test_dmon_controls_do_not_accept_other_vfa_devices(self):
        device = FakeDevice(DeviceType.VFA_VFA, VFA_Registers)
        with self.assertRaisesRegex(ValueError, "require a DMON-QUAD"):
            device.set_dmon_quad_control("OutputMultiViewer", 1)

    def test_dmon_per_window_flips_preserve_other_bits_and_read_back(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x0A] = 0xF0
        device.raw[0x0C] = 0xA0

        self.assertEqual(device.set_dmon_quad_control("MV_HFlip2", 1), 1)
        self.assertEqual(device.raw[0x0A], 0xF2)
        self.assertEqual(device.writes[-1], (0x0A, b"\xF2"))
        self.assertEqual(device.set_dmon_quad_control("MV_HFlip2", 0), 0)
        self.assertEqual(device.raw[0x0A], 0xF0)

        self.assertEqual(device.set_dmon_quad_control("MV_VFlip4", 1), 1)
        self.assertEqual(device.raw[0x0C], 0xA8)
        self.assertEqual(device.writes[-1], (0x0C, b"\xA8"))
        self.assertEqual(device.set_dmon_quad_control("MV_VFlip4", 0), 0)
        self.assertEqual(device.raw[0x0C], 0xA0)

    def test_dmon_per_window_flips_reject_non_boolean_values(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        with self.assertRaisesRegex(ValueError, "MV_HFlip1 must be 0 or 1"):
            device.set_dmon_quad_control("MV_HFlip1", 2)
        with self.assertRaisesRegex(ValueError, "unsupported register control"):
            device.set_dmon_quad_control("MV_HFlip5", 1)
        self.assertEqual(device.writes, [])

    def test_dmon_meter_pairs_preserve_adjacent_fields(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x70] = 0xA5
        device.raw[0x71] = 0x5A
        self.assertEqual(device.set_dmon_quad_control("AM_Left1", 2), 2)
        self.assertEqual(device.raw[0x70], 0xA6)
        self.assertEqual(device.set_dmon_quad_control("AM_Right4", 1), 1)
        self.assertEqual(device.raw[0x71], 0x5A)
        self.assertEqual(device.set_dmon_quad_control("AM_Left3", 0), 0)
        self.assertEqual(device.raw[0x71], 0x58)
        for invalid in (-1, 3, True):
            with self.assertRaises(ValueError):
                device.set_dmon_quad_control("AM_Left1", invalid)

    def test_dmon_yellow_start_uses_verified_half_db_register_mapping(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x7E] = 20
        self.assertEqual(device.set_dmon_quad_control("AM_YellowStart", 9.5), 9.5)
        self.assertEqual(device.raw[0x7E], 19)
        self.assertEqual(device.writes[-1], (0x7E, b"\x13"))
        self.assertEqual(device.set_dmon_quad_control("AM_YellowStart", 10), 10)
        self.assertEqual(device.raw[0x7E], 20)
        self.assertEqual(device.set_dmon_quad_control("AM_YellowStart", 100), 100)
        self.assertEqual(device.raw[0x7E], 200)
        self.assertEqual(device.set_dmon_quad_control("AM_YellowStart", 10), 10)

        for invalid in (-0.5, 100.5, 128, 9.25, True):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, "AM_YellowStart"):
                    device.set_dmon_quad_control("AM_YellowStart", invalid)

    def test_dmon_green_start_uses_adjacent_half_db_register_mapping(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x7F] = 40
        self.assertEqual(device.set_dmon_quad_control("AM_GreenStart", 19), 19)
        self.assertEqual(device.raw[0x7F], 38)
        self.assertEqual(device.writes[-1], (0x7F, b"\x26"))
        self.assertEqual(device.set_dmon_quad_control("AM_GreenStart", 20), 20)
        self.assertEqual(device.raw[0x7F], 40)
        self.assertEqual(device.set_dmon_quad_control("AM_GreenStart", 100), 100)
        self.assertEqual(device.raw[0x7F], 200)
        self.assertEqual(device.set_dmon_quad_control("AM_GreenStart", 20), 20)

        for invalid in (-0.5, 100.5, 128, 19.25, True):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, "AM_GreenStart"):
                    device.set_dmon_quad_control("AM_GreenStart", invalid)

    def test_dmon_audio_meter_combination_uses_verified_mask_and_readback(self):
        device = FakeDevice(DeviceType.VFA_MQD, VFA_Registers)
        device.raw[0x7C] = 0xA9

        self.assertEqual(device.set_dmon_quad_control("AM_Combination", 1), 1)
        self.assertEqual(device.raw[0x7C], 0xAB)
        self.assertEqual(device.writes[-1], (0x7C, b"\xAB"))
        self.assertEqual(device.set_dmon_quad_control("AM_Combination", 2), 2)
        self.assertEqual(device.raw[0x7C], 0xAD)
        self.assertEqual(device.set_dmon_quad_control("AM_Combination", 3), 3)
        self.assertEqual(device.raw[0x7C], 0xAF)
        self.assertEqual(device.set_dmon_quad_control("AM_Combination", 1), 1)
        self.assertEqual(device.raw[0x7C], 0xAB)

        for invalid in (0, 4, True):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, "AM_Combination"):
                    device.set_dmon_quad_control("AM_Combination", invalid)


if __name__ == "__main__":
    unittest.main()
