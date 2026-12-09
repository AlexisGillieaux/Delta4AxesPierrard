import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "M2"))
from delta_transform import DeltaForward4, DeltaInverse4


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("calcul", choices=("angles", "pose"))
    parser.add_argument("valeurs", nargs=4, type=float)
    args = parser.parse_args()

    if not np.isfinite(args.valeurs).all():
        parser.error("Les quatre valeurs doivent être des nombres finis.")

    fonction = DeltaInverse4 if args.calcul == "angles" else DeltaForward4
    resultat = fonction(args.valeurs)[0]
    if not np.isfinite(resultat).all():
        parser.exit(1, "Le robot ne peut pas atteindre cette pose ou ces angles.\n")

    etiquettes = (
        ("θ1", "θ2", "θ3", "θ4") if args.calcul == "angles" else ("X", "Y", "Z", "Rz")
    )
    unites = ("°",) * 4 if args.calcul == "angles" else ("mm", "mm", "mm", "°")
    for etiquette, valeur, unite in zip(etiquettes, resultat, unites):
        nombre = f"{valeur:.4f}".replace(".", ",")
        print(f"{etiquette} = {nombre} {unite}")


if __name__ == "__main__":
    main()
