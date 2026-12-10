"""Fonctions de test du robot delta."""

from collections.abc import Iterable
import random

from fonctionrasp import (
    attendre_confirmation,
    deplacement_complet_lineaire,
    deplacement_complet_joint,
    mouvementJoint,
    mouvementLineaire,
)


def FAT_Répétabilité_Coins() -> None:
    """Teste huit déplacements vers les quatre points, avec pause à chaque point."""
    pose_centre = (0, 0, 0, 0)
    poses_cardinales = {
        "Nord": (0, 25, 0, 0),
        "Sud": (25, 25, 0, 0),
        "Ouest": (0, -25, 0, 0),
        "Est": (-25, -25, 0, 0),
    }
    sequence = ("Nord", "Sud", "Est", "Ouest", "Est", "Sud", "Nord", "Ouest")

    attendre_confirmation(
        "Vérifiez le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )

    for numero, direction in enumerate(sequence, start=1):
        point = poses_cardinales[direction]
        print(f"Essai {numero}/8 : déplacement au point {direction}.")
        mouvement_effectue = mouvementLineaire(
            depart=pose_centre,
            arrivee=point,
            vitesse_mm_s=10,
            acceleration_mm_s2=30,
            vitesse_bras_deg_s=10,
            acceleration_bras_deg_s2=30,
            vitesse_axe4_deg_s=30,
            acceleration_axe4_deg_s2=50,
        )
        if not mouvement_effectue:
            raise RuntimeError(f"Le mouvement vers {direction} n'a pas été effectué.")

        attendre_confirmation(
            f"Essai {numero}/8 au point {direction} : prenez et notez la mesure, "
            "puis tapez yes pour revenir au centre."
        )

        mouvement_effectue = mouvementLineaire(
            depart=point,
            arrivee=pose_centre,
            vitesse_mm_s=10,
            acceleration_mm_s2=30,
            vitesse_bras_deg_s=10,
            acceleration_bras_deg_s2=30,
            vitesse_axe4_deg_s=30,
            acceleration_axe4_deg_s2=50,
        )
        if not mouvement_effectue:
            raise RuntimeError(f"Le retour au centre après {direction} a échoué.")

    print(
        "Test terminé. Comparez les huit mesures : la distance entre les deux "
        "points les plus éloignés doit être au maximum de 0,5 mm."
    )


Fat_Repetabilite_Coins = FAT_Répétabilité_Coins


def fat_precision_robot() -> None:
    """Visite les mêmes dix points aléatoires en mouvement linéaire puis joint."""
    pose_depart = (0, 0, 0, 0)
    points = [
        (random.uniform(-25, 25), random.uniform(-25, 25), 0, 0)
        for _ in range(10)
    ]

    print("Points aléatoires générés dans la zone XY [-25, 25] mm :")
    for numero, point in enumerate(points, start=1):
        print(f"  {numero}: {point}")
    attendre_confirmation(
        "Vérifiez les points, le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )

    for numero, point in enumerate(points, start=1):
        print(f"Phase linéaire : déplacement vers le point {numero}/10.")
        mouvement_effectue = mouvementLineaire(
            depart=pose_depart,
            arrivee=point,
            vitesse_mm_s=10,
            acceleration_mm_s2=30,
            vitesse_bras_deg_s=10,
            acceleration_bras_deg_s2=30,
            vitesse_axe4_deg_s=30,
            acceleration_axe4_deg_s2=50,
        )
        if not mouvement_effectue:
            raise RuntimeError(
                f"Le déplacement linéaire vers le point {numero}/10 a échoué."
            )

        attendre_confirmation(
            f"Phase linéaire, point {numero}/10 : prenez la mesure puis tapez yes."
        )
        pose_depart = point

    attendre_confirmation(
        "La série linéaire est terminée. Tapez yes pour lancer la série "
        "articulaire sur les mêmes points."
    )

    for numero, point in enumerate(points, start=1):
        print(f"Phase articulaire : déplacement vers le point {numero}/10.")
        mouvement_effectue = mouvementJoint(
            depart=pose_depart,
            arrivee=point,
            vitesse_moteurs_deg_s=10,
            acceleration_moteurs_deg_s2=30,
            vitesse_axe4_deg_s=30,
            acceleration_axe4_deg_s2=50,
        )
        if not mouvement_effectue:
            raise RuntimeError(
                f"Le déplacement articulaire vers le point {numero}/10 a échoué."
            )

        attendre_confirmation(
            f"Phase articulaire, point {numero}/10 : prenez la mesure puis tapez yes."
        )
        pose_depart = point

    print("Comparaison linéaire/articulaire terminée au point 10.")


def fat_linear(
    point_a: Iterable[float],
    point_b: Iterable[float],
    point_c: Iterable[float],
) -> bool:
    """Suit le parcours linéaire A → B → C → A sans demander de confirmation."""
    pose_a = tuple(point_a)
    pose_b = tuple(point_b)
    pose_c = tuple(point_c)
    deplacement_complet_lineaire((pose_a, pose_b, pose_c, pose_a))

def fat_joint(
    point_a: Iterable[float],
    point_b: Iterable[float],
    point_c: Iterable[float],
) -> bool:
    """Suit le parcours articulaire A → B → C → A sans demander de confirmation."""
    pose_a = tuple(point_a)
    pose_b = tuple(point_b)
    pose_c = tuple(point_c)
    deplacement_complet_joint((pose_a, pose_b, pose_c, pose_a))
