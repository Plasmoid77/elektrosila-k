import json
import unittest
from dataclasses import FrozenInstanceError

from elektrosila.domain import (
    CalculationStep,
    CheckResult,
    CheckSeverity,
    DesignChoices,
    MotorGeometry,
    MotorSpec,
    OverallStatus,
    SlotGeometry,
)
from elektrosila.reference import catalog, curves, steel


class ReferenceAndDomainTests(unittest.TestCase):
    def test_catalog_lookup_variant8_and_dash_rejection(self):
        rows = catalog.adfr_catalog_candidates(90.0, 1000.0)
        self.assertTrue(rows)
        self.assertIn(280, [r["height_mm"] for r in rows])
        self.assertEqual(catalog.outer_diameter_mm(280), 520.0)
        self.assertEqual(catalog.air_gap_mm(280, 6), 0.8)
        self.assertEqual(catalog.slot_pair(280, 6), (72, 81))
        # Dash cell in Table 9-1 (2-pole ADFR is not listed)
        self.assertEqual(catalog.adfr_catalog_candidates(90.0, 3000.0), [])

    def test_rotor_bar_catalog_includes_variant8_strip_and_large_bars(self):
        bars = catalog.rotor_bars()
        ids = {b["id"] for b in bars}
        self.assertIn("APP2_19.5x2.10", ids)
        self.assertTrue(any(b["area_mm2"] > 100.0 for b in bars))

    def test_voltage_catalog_allows_380_660_and_400_690(self):
        for v in (380.0, 400.0, 660.0, 690.0):
            self.assertTrue(catalog.is_valid_voltage(v, height_mm=280))
        self.assertFalse(catalog.is_valid_voltage(6000.0, height_mm=280))
        self.assertTrue(catalog.is_valid_voltage(6000.0, height_mm=400))
        self.assertFalse(catalog.is_valid_voltage(380.0, height_mm=400))

    def test_curves_preindexed_no_extrapolation_and_no_overlap(self):
        eta_90 = curves.evaluate_eta(90.0, 6, adfr_ip23=True)
        self.assertAlmostEqual(eta_90.value, 0.92, delta=0.025)
        cos_400 = curves.evaluate_cos_phi(400.0, 6, adfr_ip23=True)
        self.assertGreater(cos_400.value, 0.80)
        self.assertLess(cos_400.value, 0.96)
        with self.assertRaises(ValueError):
            curves.evaluate_curve("9-1_p6", 5000.0)

    def test_steel_2312_interpolation_and_app15(self):
        self.assertAlmostEqual(steel.steel_2312_tooth_h(1.00, 0.0), 4.03, places=2)
        self.assertAlmostEqual(steel.steel_2312_tooth_h(1.80, 0.0), 27.0, places=1)
        self.assertAlmostEqual(steel.steel_2312_yoke_h(1.55), 10.9, places=1)
        self.assertAlmostEqual(steel.steel_2312_base_h(0.78), 1.31, places=2)
        # Saturated tooth (App. 15) must work in (1.80, 2.07) without scan gap crash
        h_sat = steel.steel_2312_tooth_h(1.87, 0.68)
        self.assertGreater(h_sat, 20.0)
        self.assertLess(h_sat, 40.0)

    def test_domain_dataclasses_frozen_and_serializable(self):
        spec = MotorSpec(p2_kw=90.0, speed_rpm=1000.0, speed_kind="synchronous")
        with self.assertRaises(FrozenInstanceError):
            spec.p2_kw = 100.0  # type: ignore[misc]
        chk = CheckResult(
            id="LAMBDA_LIMIT",
            title="Относительная длина сердечника",
            severity=CheckSeverity.PASS,
            actual=0.50,
            limit="<= 0.92",
        )
        step = CalculationStep(
            id="sync_speed",
            title="Синхронная частота вращения",
            formula="n1 = 60*f/p",
            value=1000.0,
            unit="об/мин",
            source="(9-1)",
        )
        payload = json.dumps({"spec": spec.to_dict(), "chk": chk.to_dict(), "step": step.to_dict()})
        self.assertIn("LAMBDA_LIMIT", payload)
        choices = DesignChoices()
        self.assertEqual(choices.m_t_prime, 1.48)
        self.assertEqual(OverallStatus.PASS.value, "PASS")
        slot = SlotGeometry(
            kind="rectangular_semi_open",
            depth_mm=40.0,
            width_mm=8.8,
            opening_mm=5.8,
            opening_height_mm=1.0,
            wedge_height_mm=3.0,
        )
        geom = MotorGeometry(
            dn1_mm=520.0,
            d1_mm=371.0,
            l1_mm=185.0,
            dn2_mm=369.4,
            d2_mm=120.0,
            l2_mm=190.0,
            delta_mm=0.8,
            z1=72,
            z2=81,
            stator_slot=slot,
            rotor_slot=slot,
            axial_ducts_count=12,
            axial_duct_diameter_mm=40.0,
        )
        self.assertEqual(geom.to_dict()["z1"], 72)


if __name__ == "__main__":
    unittest.main()
