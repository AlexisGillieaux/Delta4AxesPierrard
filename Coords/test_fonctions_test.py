import unittest
from unittest.mock import patch

import Fonctions_Test as tests


class AllerATests(unittest.TestCase):
    def test_returns_position_reread_from_teensy_after_moving(self) -> None:
        position_initiale = (1.0, 2.0, -300.0, 0.0)
        position_reelle = (9.8, 0.1, -300.2, -0.3)
        with (
            patch.object(tests, "attendre_fin_mouvement"),
            patch.object(
                tests,
                "getposition",
                side_effect=(position_initiale, position_reelle),
            ),
            patch.object(tests, "mouvementJoint", return_value=True) as mouvement,
        ):
            resultat = tests._aller_a((10.0, 0.0, -300.0, 0.0), repere="robot")

        self.assertEqual(resultat, position_reelle)
        self.assertEqual(mouvement.call_args.kwargs["depart"], position_initiale)


class ZoneTests(unittest.TestCase):
    def test_preflight_rejects_pose_outside_z_limits(self) -> None:
        for z in (tests._Z_MIN_MM - 0.1, tests._Z_MAX_MM + 0.1):
            with self.subTest(z=z), self.assertRaisesRegex(ValueError, "z ="):
                tests._verifier_zone(((0, 0, z, 0),), repere="robot")

    def test_preflight_accepts_inclusive_z_limits(self) -> None:
        self.assertEqual(
            tests._verifier_zone(
                (
                    (0, 0, tests._Z_MIN_MM, 0),
                    (0, 0, tests._Z_MAX_MM, 0),
                ),
                repere="robot",
            ),
            [
                (0.0, 0.0, tests._Z_MIN_MM, 0.0),
                (0.0, 0.0, tests._Z_MAX_MM, 0.0),
            ],
        )


if __name__ == "__main__":
    unittest.main()
