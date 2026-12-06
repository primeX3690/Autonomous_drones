import importlib.util
import json
import math
import pathlib
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("airframe_sizing", ROOT / "tools" / "airframe_sizing.py")
if SPEC is None or SPEC.loader is None:
    raise RuntimeError("Could not load tools/airframe_sizing.py")
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


class AirframeSizingTests(unittest.TestCase):
    def test_geometry_metrics(self):
        result = module.calculate({
            "wingspan_m": 8.0, "root_chord_m": 0.9, "tip_chord_m": 0.62,
            "concept_mass_kg": 75.0
        })
        self.assertAlmostEqual(result["wing_planform_area_m2"], 6.08, places=3)
        self.assertGreater(result["aspect_ratio"], 10.0)
        self.assertTrue(math.isfinite(result["idealized_stall_speed_m_s"]))

    def test_rejects_invalid_input(self):
        with self.assertRaises(ValueError):
            module.calculate({"wingspan_m": -1, "root_chord_m": 0.9,
                              "tip_chord_m": 0.6, "concept_mass_kg": 50})

    def test_expanded_concept_metrics(self):
        config = json.loads((ROOT / "config" / "airframe_sizing_example.json").read_text(
            encoding="utf-8"
        ))
        result = module.calculate(config)
        properties = result["mass_properties"]
        self.assertEqual(properties["status"], "POINT_MASS_ESTIMATE_NOT_VALIDATED")
        self.assertAlmostEqual(properties["total_mass_kg"], 75.0)
        self.assertEqual(len(properties["center_of_gravity_body_m"]), 3)
        self.assertGreater(properties["inertia_tensor_body_kg_m2"]["ixx"], 0.0)
        self.assertGreater(properties["inertia_tensor_body_kg_m2"]["iyy"], 0.0)
        self.assertTrue(result["payload_integration"]["fits"])
        self.assertAlmostEqual(result["structural_loads"]["limit_load_n"],
                               75.0 * 9.80665 * 2.5, places=2)
        self.assertEqual(result["aerodynamic_model"]["status"],
                         "ASSUMED_PARABOLIC_POLAR_NOT_VALIDATED")
        self.assertGreater(result["propulsion_energy"]["estimated_endurance_h"], 0.0)
        self.assertGreater(result["propulsion_energy"]["estimated_range_km"], 0.0)

    def test_rejects_mass_breakdown_that_does_not_match_total(self):
        config = {
            "wingspan_m": 8.0,
            "root_chord_m": 0.9,
            "tip_chord_m": 0.62,
            "concept_mass_kg": 75.0,
            "mass_components": [
                {"name": "airframe", "mass_kg": 20.0, "position_body_m": [0.0, 0.0, 0.0]}
            ],
        }
        with self.assertRaisesRegex(ValueError, "must match concept_mass_kg"):
            module.calculate(config)

    def test_payload_dimension_overflow_is_reported(self):
        config = {
            "wingspan_m": 8.0,
            "root_chord_m": 0.9,
            "tip_chord_m": 0.62,
            "concept_mass_kg": 75.0,
            "payload_bay": {"length_m": 1.0, "width_m": 0.5, "height_m": 0.3},
            "payload": {"length_m": 1.1, "width_m": 0.4, "height_m": 0.2},
        }
        result = module.calculate(config)
        self.assertFalse(result["payload_integration"]["fits"])
        self.assertFalse(result["payload_integration"]["checks"]["length_m"])


if __name__ == "__main__":
    unittest.main()
