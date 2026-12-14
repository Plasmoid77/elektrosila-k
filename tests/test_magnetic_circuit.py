import math
import unittest

from elektrosila.calculation.circuit import calc_circuit
from elektrosila.calculation.dimensions import calc_dimensions
from elektrosila.calculation.magnetic import calc_magnetic, trapezoidal_tooth_kz
from elektrosila.calculation.rotor_wound import calc_rotor_wound
from elektrosila.calculation.stator import calc_stator
from elektrosila.domain import DesignChoices, MotorSpec


class MagneticAndCircuitTests(unittest.TestCase):
    def _variant8_stages(self, **override_choices):
        spec = MotorSpec(p2_kw=90.0, speed_rpm=1000.0, speed_kind="synchronous", voltage_v=380.0, connection="delta")
        base_kw = dict(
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
        base_kw.update(override_choices)
        choices = DesignChoices(**base_kw)
        dims = calc_dimensions(spec, choices).value
        assert dims is not None
        stator = calc_stator(spec, dims, choices).value
        assert stator is not None
        rotor = calc_rotor_wound(spec, dims, stator, choices).value
        assert rotor is not None
        return spec, choices, dims, stator, rotor

    def test_magnetic_trap_slot_kz_includes_minus_one(self):
        # Regression test for FAZA magnetic.py:70 bug where '- 1' was omitted
        kz = trapezoidal_tooth_kz(d1_mm=300.0, hp1_mm=24.0, z1=48, bz_mm=10.0, kc=0.97)
        expected = math.pi * (300.0 + 16.0) / 48.0 / (10.0 * 0.97) - 1.0
        self.assertAlmostEqual(kz, expected, places=6)

    def test_magnetic_and_circuit_variant8(self):
        spec, choices, dims, stator, rotor = self._variant8_stages()
        mag_out = calc_magnetic(spec, dims, stator, rotor, choices)
        self.assertTrue(mag_out.ok)
        mag = mag_out.value
        assert mag is not None
        self.assertAlmostEqual(mag.k_delta, 1.26, delta=0.02)
        self.assertAlmostEqual(mag.f_total_a, 930.0, delta=35.0)
        self.assertAlmostEqual(mag.i_m_a, 23.3, delta=1.0)
        self.assertLess(mag.k_nas, 1.7)

        cir_out = calc_circuit(spec, dims, stator, rotor, mag, choices)
        self.assertTrue(cir_out.ok)
        cir = cir_out.value
        assert cir is not None
        self.assertAlmostEqual(cir.r1_20_ohm, 0.0849, delta=0.003)
        self.assertAlmostEqual(cir.r2_prime_20_ohm, 0.1352, delta=0.005)
        self.assertAlmostEqual(cir.x1_ohm, 0.528, delta=0.015)
        self.assertAlmostEqual(cir.x2_prime_ohm, 0.761, delta=0.025)

    def test_circuit_uses_actual_wedge_height_and_allows_690v(self):
        spec_30, choices_30, dims_30, st_30, rt_30 = self._variant8_stages(wedge_height_stator_mm=3.0)
        mag_30 = calc_magnetic(spec_30, dims_30, st_30, rt_30, choices_30).value
        assert mag_30 is not None
        cir_30 = calc_circuit(spec_30, dims_30, st_30, rt_30, mag_30, choices_30).value
        assert cir_30 is not None

        spec_35, choices_35, dims_35, st_35, rt_35 = self._variant8_stages(wedge_height_stator_mm=3.5)
        mag_35 = calc_magnetic(spec_35, dims_35, st_35, rt_35, choices_35).value
        assert mag_35 is not None
        cir_35 = calc_circuit(spec_35, dims_35, st_35, rt_35, mag_35, choices_35).value
        assert cir_35 is not None
        # Actual wedge height must change slot permeance lambda_p1 (regression for FAZA resistance.py:47)
        self.assertNotAlmostEqual(cir_30.lambda_p1, cir_35.lambda_p1, places=3)

        # 690 V must NOT abort in circuit stage (regression for FAZA resistance.py:58-64)
        spec_690 = MotorSpec(p2_kw=90.0, speed_rpm=1000.0, voltage_v=690.0, connection="star")
        dims_690 = calc_dimensions(spec_690, choices_30).value
        assert dims_690 is not None
        st_690 = calc_stator(spec_690, dims_690, choices_30).value
        assert st_690 is not None
        rt_690 = calc_rotor_wound(spec_690, dims_690, st_690, choices_30).value
        assert rt_690 is not None
        mag_690 = calc_magnetic(spec_690, dims_690, st_690, rt_690, choices_30).value
        assert mag_690 is not None
        cir_690 = calc_circuit(spec_690, dims_690, st_690, rt_690, mag_690, choices_30)
        self.assertTrue(cir_690.ok)


if __name__ == "__main__":
    unittest.main()
