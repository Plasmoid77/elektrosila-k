import unittest

from elektrosila.calculation.dimensions import calc_dimensions
from elektrosila.calculation.rotor_wound import build_motor_geometry, calc_rotor_wound
from elektrosila.calculation.stator import calc_stator
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec


class DimensionsStatorRotorTests(unittest.TestCase):
    def _variant8_inputs(self):
        spec = MotorSpec(
            p2_kw=90.0,
            speed_rpm=1000.0,
            speed_kind="synchronous",
            voltage_v=380.0,
            connection="delta",
        )
        choices = DesignChoices(
            shaft_height_mm=280,
            d1_mm=371.0,
            k_ob1_preliminary=0.92,
            coil_pitch_slots=10,
            parallel_branches=2,
            conductors_per_slot=16,
            stator_wire_id="PETP155_1.8x3",
            stator_ca=2,
            stator_cb=1,
            b_c1_t=1.55,
            b_z1_max_t=1.80,
            wedge_height_stator_mm=3.0,
            rotor_bar_id="APP2_19.5x2.10",
            rotor_elementary_count=1,
            b_z2_max_t=1.90,
            axial_ducts_count=12,
            axial_duct_diameter_mm=40.0,
        )
        return spec, choices

    def test_dimensions_variant8_and_l2_plus_5(self):
        spec, choices = self._variant8_inputs()
        out = calc_dimensions(spec, choices)
        self.assertTrue(out.ok)
        d = out.value
        assert d is not None
        self.assertEqual(d.poles, 6)
        self.assertEqual(d.height_mm, 280)
        self.assertEqual(d.dn1_mm, 520.0)
        self.assertEqual(d.d1_mm, 371.0)
        self.assertEqual(d.l1_mm, 185.0)
        # Critical fix vs FAZA v0.15: l2 = l1 + 5 for h > 250 mm (190 mm, not 180 mm)
        self.assertEqual(d.l2_mm, 190.0)
        self.assertEqual(d.delta_mm, 0.8)
        self.assertEqual((d.z1, d.z2), (72, 81))

    def test_dimensions_unsupported_frequency_and_catalog_dash(self):
        bad_freq = calc_dimensions(MotorSpec(p2_kw=90.0, speed_rpm=1000.0, frequency_hz=60.0), DesignChoices())
        self.assertFalse(bad_freq.ok)
        self.assertTrue(any(c.severity == CheckSeverity.UNSUPPORTED for c in bad_freq.checks))

        dash_pair = calc_dimensions(MotorSpec(p2_kw=90.0, speed_rpm=3000.0), DesignChoices())
        self.assertFalse(dash_pair.ok)
        self.assertTrue(any(c.severity == CheckSeverity.UNSUPPORTED for c in dash_pair.checks))

    def test_stator_rect_semi_open_variant8_and_warning_not_fail(self):
        spec, choices = self._variant8_inputs()
        dims = calc_dimensions(spec, choices).value
        assert dims is not None
        out = calc_stator(spec, dims, choices)
        self.assertTrue(out.ok)
        s = out.value
        assert s is not None
        self.assertEqual(s.turns_per_phase, 96)
        self.assertAlmostEqual(s.hp1_mm, 40.0, delta=0.2)
        self.assertAlmostEqual(s.bp1_mm, 8.8, delta=0.1)
        self.assertAlmostEqual(s.hc1_mm, 34.5, delta=0.2)
        self.assertAlmostEqual(s.b_z1_max_t, 1.80, delta=0.05)
        self.assertEqual(s.wire_insulation_double_mm, 0.15)
        # Empirical 10% yoke/slot heuristic must be WARNING, never FAIL
        bal = [c for c in out.checks if c.id == "YOKE_SLOT_BALANCE_STATOR"]
        self.assertEqual(len(bal), 1)
        self.assertEqual(bal[0].severity, CheckSeverity.WARNING)
        self.assertFalse(any(c.severity == CheckSeverity.FAIL for c in out.checks))

    def test_rotor_wound_variant8_and_large_bars_enabled(self):
        spec, choices = self._variant8_inputs()
        dims = calc_dimensions(spec, choices).value
        assert dims is not None
        stator = calc_stator(spec, dims, choices).value
        assert stator is not None
        out = calc_rotor_wound(spec, dims, stator, choices)
        self.assertTrue(out.ok)
        r = out.value
        assert r is not None
        self.assertAlmostEqual(r.hp2_mm, 47.3, delta=0.2)
        self.assertAlmostEqual(r.bp2_mm, 4.0, delta=0.05)
        self.assertAlmostEqual(r.hc2_mm, 66.4, delta=0.3)
        self.assertLessEqual(r.ring_voltage_v, 1200.0)
        # Empirical 10% rotor yoke/slot balance must be WARNING, never FAIL
        bal = [c for c in out.checks if c.id == "YOKE_SLOT_BALANCE_ROTOR"]
        self.assertEqual(len(bal), 1)
        self.assertEqual(bal[0].severity, CheckSeverity.WARNING)
        # Verify large rotor bar (> 100 mm2) is NOT silently rejected when explicitly selected
        large_choices = DesignChoices(**{**choices.to_dict(), "rotor_bar_id": "APP2_35.0x3.53", "k_mk_pair": (1.0, 13.0)})
        out_large = calc_rotor_wound(spec, dims, stator, large_choices)
        self.assertIsNotNone(out_large.value)
        assert out_large.value is not None
        self.assertGreater(out_large.value.bar_area_mm2, 100.0)
        # Unified geometry contract
        geom = build_motor_geometry(dims, stator, r)
        self.assertEqual(geom.dn1_mm, 520.0)
        self.assertEqual(geom.z2, 81)
        self.assertAlmostEqual(geom.rotor_slot.depth_mm, 47.3, delta=0.2)


if __name__ == "__main__":
    unittest.main()
