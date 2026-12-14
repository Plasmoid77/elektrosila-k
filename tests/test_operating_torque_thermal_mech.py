import unittest

from elektrosila.calculation.circuit import calc_circuit
from elektrosila.calculation.dimensions import calc_dimensions
from elektrosila.calculation.magnetic import calc_magnetic
from elektrosila.calculation.mechanical import calc_mechanical
from elektrosila.calculation.operating import calc_operating
from elektrosila.calculation.rotor_wound import calc_rotor_wound
from elektrosila.calculation.stator import calc_stator
from elektrosila.calculation.thermal import calc_thermal
from elektrosila.calculation.torque import calc_torque
from elektrosila.domain import CheckSeverity, DesignChoices, MotorSpec


class OperatingTorqueThermalMechanicalTests(unittest.TestCase):
    def _variant8_chain(self, spec_kw=None, choice_kw=None):
        s_kw = dict(p2_kw=90.0, speed_rpm=1000.0, speed_kind="synchronous", voltage_v=380.0, connection="delta")
        if spec_kw:
            s_kw.update(spec_kw)
        spec = MotorSpec(**s_kw)
        c_kw = dict(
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
            k_mx=6.5,
        )
        if choice_kw:
            c_kw.update(choice_kw)
        choices = DesignChoices(**c_kw)
        dims = calc_dimensions(spec, choices).value
        assert dims is not None
        stator = calc_stator(spec, dims, choices).value
        assert stator is not None
        rotor = calc_rotor_wound(spec, dims, stator, choices).value
        assert rotor is not None
        mag = calc_magnetic(spec, dims, stator, rotor, choices).value
        assert mag is not None
        cir = calc_circuit(spec, dims, stator, rotor, mag, choices).value
        assert cir is not None
        return spec, choices, dims, stator, rotor, mag, cir

    def test_operating_nominal_and_circle_variant8(self):
        spec, choices, dims, stator, rotor, mag, cir = self._variant8_chain()
        op_out = calc_operating(spec, dims, stator, rotor, mag, cir, choices)
        self.assertTrue(op_out.ok)
        op = op_out.value
        assert op is not None
        self.assertAlmostEqual(op.nominal.eta_pct, 89.6, delta=0.5)
        self.assertAlmostEqual(op.nominal.cos_phi, 0.862, delta=0.015)
        self.assertAlmostEqual(op.nominal.slip, 0.052, delta=0.005)
        self.assertEqual(len(op.working_points), 5)
        slips = [pt.slip for pt in op.working_points]
        self.assertEqual(slips, sorted(slips))
        self.assertGreaterEqual(op.circle.d_circle_mm, 180.0)
        self.assertLessEqual(op.circle.d_circle_mm, 320.0)

    def test_nominal_loaded_speed_mismatch_fails_check(self):
        spec, choices, dims, stator, rotor, mag, cir = self._variant8_chain(
            spec_kw=dict(speed_rpm=850.0, speed_kind="nominal_loaded", poles=6)
        )
        op_out = calc_operating(spec, dims, stator, rotor, mag, cir, choices)
        speed_checks = [c for c in op_out.checks if c.id == "INPUT_NOMINAL_SPEED_VS_CALCULATED"]
        self.assertEqual(len(speed_checks), 1)
        self.assertEqual(speed_checks[0].severity, CheckSeverity.FAIL)

    def test_torque_variant8(self):
        spec, choices, dims, stator, rotor, mag, cir = self._variant8_chain()
        op = calc_operating(spec, dims, stator, rotor, mag, cir, choices).value
        assert op is not None
        tq_out = calc_torque(spec, dims, stator, rotor, cir, op, choices)
        self.assertTrue(tq_out.ok)
        tq = tq_out.value
        assert tq is not None
        self.assertAlmostEqual(tq.m_max_ratio, 1.74, delta=0.08)
        self.assertAlmostEqual(tq.s_critical, 0.167, delta=0.015)

    def test_thermal_variant8_and_class_limit_failure(self):
        spec, choices, dims, stator, rotor, mag, cir = self._variant8_chain()
        op = calc_operating(spec, dims, stator, rotor, mag, cir, choices).value
        assert op is not None
        th_out = calc_thermal(spec, dims, stator, rotor, cir, op, choices)
        self.assertTrue(th_out.ok)
        th = th_out.value
        assert th is not None
        self.assertAlmostEqual(th.stator_temp_c, 120.1, delta=5.0)
        self.assertAlmostEqual(th.rotor_temp_c, 141.9, delta=6.0)
        self.assertFalse(any(c.id == "THERMAL_CLASS_LIMIT" and c.severity == CheckSeverity.FAIL for c in th_out.checks))

        # Double-sided insulation factor (1.0) pushes rotor over 155 °C -> MUST emit FAIL
        spec2, choices2, dims2, st2, rt2, mg2, cir2 = self._variant8_chain(
            choice_kw=dict(insulation_one_sided_factor=1.0)
        )
        op2 = calc_operating(spec2, dims2, st2, rt2, mg2, cir2, choices2).value
        assert op2 is not None
        th_fail = calc_thermal(spec2, dims2, st2, rt2, cir2, op2, choices2)
        self.assertTrue(any(c.id == "THERMAL_CLASS_LIMIT" and c.severity == CheckSeverity.FAIL for c in th_fail.checks))

    def test_mechanical_variant8(self):
        spec, choices, dims, stator, rotor, mag, cir = self._variant8_chain()
        mech_out = calc_mechanical(spec, dims, stator, rotor, choices)
        self.assertTrue(mech_out.ok)
        mech = mech_out.value
        assert mech is not None
        self.assertAlmostEqual(mech.total_mass_kg, 627.0, delta=20.0)
        self.assertAlmostEqual(mech.inertia_kg_m2, 2.41, delta=0.10)


if __name__ == "__main__":
    unittest.main()
