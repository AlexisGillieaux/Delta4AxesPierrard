import unittest

from fonctionrasp import _decoder_position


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


if __name__ == "__main__":
    unittest.main()
