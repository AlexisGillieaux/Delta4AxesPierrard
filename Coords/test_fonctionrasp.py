import unittest
from unittest.mock import patch

import trajectoires4Axes
from fonctionrasp import (
    _Z_MAX_MM,
    _Z_MIN_MM,
    _decoder_position,
    _verifier_limite_xy,
    _verifier_matrice_action,
    _position_cible_relative_axe4,
    homing,
    mouvement_point_joint_axe4,
    mouvement_point_lineaire_axe4,
    set_homing,
)


class DecoderPositionTests(unittest.TestCase):
    def test_decodes_legacy_three_coordinate_response(self) -> None:
        self.assertEqual(
            _decoder_position("POSITION 0.000 0.000 -282.843"),
            (0.0, 0.0, -282.843, 0.0),
        )

    def test_decodes_response_including_fourth_axis(self) -> None:
        self.assertEqual(
            _decoder_position("POSITION 0.000 0.000 -282.843 -0.264"),
            (0.0, 0.0, -282.843, -0.264),
        )

    def test_rejects_unexpected_response_shape(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "Réponse inattendue"):
            _decoder_position("POSITION 0.000 -282.843")

    def test_action_zone_accepts_inclusive_z_boundaries(self) -> None:
        self.assertEqual(_verifier_limite_xy((0, 0, _Z_MIN_MM, 0), "pose")[2], _Z_MIN_MM)
        self.assertEqual(_verifier_limite_xy((0, 0, _Z_MAX_MM, 0), "pose")[2], _Z_MAX_MM)

    def test_action_zone_rejects_z_outside_boundaries(self) -> None:
        for z in (_Z_MIN_MM - 0.1, _Z_MAX_MM + 0.1):
            with self.subTest(z=z), self.assertRaisesRegex(ValueError, "coordonnée z"):
                _verifier_limite_xy((0, 0, z, 0), "pose")

    def test_set_homing_rejects_z_outside_action_zone_before_uart(self) -> None:
        with self.assertRaisesRegex(ValueError, "coordonnée z"):
            set_homing(0, 0, -299.9, 0)

    def test_matrix_preflight_checks_every_decoded_pose(self) -> None:
        pose = trajectoires4Axes.DeltaInverse4(((0, 0, _Z_MAX_MM + 1, 0),))[0]
        point = [round(angle * 100) for angle in pose] + [10]
        with self.assertRaisesRegex(ValueError, "sort de la zone d'action"):
            _verifier_matrice_action((point,))

    def test_homing_waits_until_teensy_reports_motion_done(self) -> None:
        with (
            patch("fonctionrasp._envoyer_commande_teensy", return_value=True),
            patch("fonctionrasp.attendre_fin_mouvement") as attendre,
        ):
            self.assertTrue(homing())

        attendre.assert_called_once_with()

    def test_axis4_relative_target_enforces_limits(self) -> None:
        with (
            patch("fonctionrasp.attendre_fin_mouvement"),
            patch("fonctionrasp.getposition", return_value=(0, 0, -350, 160)),
        ):
            depart, arrivee = _position_cible_relative_axe4(10)
            self.assertEqual(depart[3], 160)
            self.assertEqual(arrivee[3], 170)

            with self.assertRaisesRegex(ValueError, "dépasserait les limites"):
                _position_cible_relative_axe4(11)

    def test_joint_axis4_command_sends_robot_frame_relative_pose(self) -> None:
        position = (2.0, 3.0, -350.0, -160.0)
        with (
            patch("fonctionrasp.attendre_fin_mouvement"),
            patch("fonctionrasp.getposition", return_value=position),
            patch("fonctionrasp.mouvementJoint", return_value=True) as mouvement,
        ):
            self.assertTrue(mouvement_point_joint_axe4(-10))

        self.assertEqual(mouvement.call_args.kwargs["depart"], position)
        self.assertEqual(
            mouvement.call_args.kwargs["arrivee"],
            [2.0, 3.0, -350.0, -170.0],
        )
        self.assertEqual(mouvement.call_args.kwargs["repere"], "robot")

    def test_linear_axis4_command_sends_robot_frame_relative_pose(self) -> None:
        position = (2.0, 3.0, -350.0, 160.0)
        with (
            patch("fonctionrasp.attendre_fin_mouvement"),
            patch("fonctionrasp.getposition", return_value=position),
            patch("fonctionrasp.mouvementLineaire", return_value=True) as mouvement,
        ):
            self.assertTrue(mouvement_point_lineaire_axe4(10))

        self.assertEqual(mouvement.call_args.kwargs["depart"], position)
        self.assertEqual(
            mouvement.call_args.kwargs["arrivee"],
            [2.0, 3.0, -350.0, 170.0],
        )
        self.assertEqual(mouvement.call_args.kwargs["repere"], "robot")


if __name__ == "__main__":
    unittest.main()
