import unittest

import trajectoires4Axes
from fonctionrasp import (
    _decoder_position,
    _verifier_limite_xy,
    _verifier_matrice_action,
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
        self.assertEqual(_verifier_limite_xy((0, 0, -490, 0), "pose")[2], -490.0)
        self.assertEqual(_verifier_limite_xy((0, 0, -300, 0), "pose")[2], -300.0)

    def test_action_zone_rejects_z_outside_boundaries(self) -> None:
        for z in (-490.1, -299.9):
            with self.subTest(z=z), self.assertRaisesRegex(ValueError, "coordonnée z"):
                _verifier_limite_xy((0, 0, z, 0), "pose")

    def test_set_homing_rejects_z_outside_action_zone_before_uart(self) -> None:
        with self.assertRaisesRegex(ValueError, "coordonnée z"):
            set_homing(0, 0, -299.9, 0)

    def test_matrix_preflight_checks_every_decoded_pose(self) -> None:
        pose = trajectoires4Axes.DeltaInverse4(((0, 0, -299, 0),))[0]
        point = [round(angle * 100) for angle in pose] + [10]
        with self.assertRaisesRegex(ValueError, "sort de la zone d'action"):
            _verifier_matrice_action((point,))


if __name__ == "__main__":
    unittest.main()
