"""Fonctions de test du robot delta.

Les mouvements de fonctionrasp.py rendent la main dès leur lancement (le Teensy les met en file) :
on appelle attendre_fin_mouvement() avant chaque mesure et avant chaque lecture de position.
"""

from collections.abc import Iterable
import math
import random

import trajectoires4Axes
from fonctionrasp import (
    _repere_choisi,  # aucune fonction publique ne donne le repère utilisateur gardé par le Teensy
    attendre_confirmation,
    attendre_fin_mouvement,
    deplacement_complet_joint,
    deplacement_complet_lineaire,
    getposition,
    mouvementJoint,
    mouvementLineaire,
)

# Hauteur des tests (mm, repère robot : z = 0 est l'axe des moteurs, hors de portée). Les deux tests
# qui l'utilisent restent dans le repère robot, même si un repère utilisateur est actif.
Z_TEST = -350

# Zone d'action des tests : disque de 250 mm de rayon autour du point x = 0, y = 0 du repère robot.
# Même limite que fonctionrasp.py (x² + y² < 250²), mais vérifiée pour TOUS les points du test
# avant le premier mouvement : un test ne s'arrête plus au milieu à cause d'un point hors zone.
RAYON_ZONE_MM = 250


def _verifier_zone(
    poses: Iterable[Iterable[float]],
    repere: str | None = None,
) -> list[tuple[float, float, float, float]]:
    """Vérifie que toutes les poses [x, y, z, rz] sont dans la zone d'action, sans bouger le robot.

    repere : celui des poses, "robot", "utilisateur", ou None pour le repère actif. La zone est
    toujours vérifiée dans le repère robot. Retourne les poses en tuples de quatre nombres.
    """
    resultat = []
    for numero, pose in enumerate(poses, start=1):
        try:
            pose = tuple(float(valeur) for valeur in pose)
        except (TypeError, ValueError) as erreur:
            raise ValueError(f"La pose {numero} doit contenir quatre nombres [x, y, z, rz].") from erreur
        if len(pose) != 4 or not all(math.isfinite(valeur) for valeur in pose):
            raise ValueError(f"La pose {numero} doit contenir quatre nombres finis [x, y, z, rz].")
        resultat.append(pose)

    user_frame = _repere_choisi(repere, "/dev/serial0", 115200, 2)
    if user_frame is None:
        poses_robot = resultat
    else:
        poses_robot = trajectoires4Axes.tf.poses4_user_to_base(resultat, user_frame)

    for numero, (pose, pose_robot) in enumerate(zip(resultat, poses_robot), start=1):
        x, y = float(pose_robot[0]), float(pose_robot[1])
        if x**2 + y**2 >= RAYON_ZONE_MM**2:
            raise ValueError(
                f"La pose {numero} {pose} est hors de la zone d'action : elle est à "
                f"{math.hypot(x, y):.1f} mm du point (0, 0) du repère robot, il faut moins de "
                f"{RAYON_ZONE_MM} mm. Aucun mouvement n'a été lancé."
            )
    return resultat


def _aller_a(pose: Iterable[float], repere: str | None = None) -> None:
    """Amène le robot, d'où qu'il soit, à la pose de départ d'un test, et attend qu'il y soit.

    Le Teensy refuse un mouvement dont le départ n'est pas la position du robot.
    """
    pose = tuple(pose)
    attendre_fin_mouvement()  # sinon getposition() lit une position en plein mouvement
    position = getposition(repere=repere)
    if math.dist(position[:3], pose[:3]) < 1:
        return
    print(f"Déplacement vers le départ du test : {pose}.")
    mouvementJoint(
        depart=position,
        arrivee=pose,
        vitesse_moteurs_deg_s=20,          # l'allure du homing du Teensy
        acceleration_moteurs_deg_s2=40,
        vitesse_axe4_deg_s=30,
        acceleration_axe4_deg_s2=50,
        repere=repere,
    )
    attendre_fin_mouvement()


def FAT_Répétabilité_Coins() -> None:
    """Teste huit déplacements vers les quatre points, avec pause à chaque point."""
    pose_centre = (0, 0, Z_TEST, 0)
    poses_cardinales = {
        "Nord": (0, 25, Z_TEST, 0),
        "Sud": (25, 25, Z_TEST, 0),
        "Ouest": (0, -25, Z_TEST, 0),
        "Est": (-25, -25, Z_TEST, 0),
    }
    sequence = ("Nord", "Sud", "Est", "Ouest", "Est", "Sud", "Nord", "Ouest")
    _verifier_zone([pose_centre, *poses_cardinales.values()], repere="robot")

    attendre_confirmation(
        "Vérifiez le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )
    _aller_a(pose_centre, repere="robot")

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
            repere="robot",
        )
        if not mouvement_effectue:
            raise RuntimeError(f"Le mouvement vers {direction} n'a pas été effectué.")
        attendre_fin_mouvement()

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
            repere="robot",
        )
        if not mouvement_effectue:
            raise RuntimeError(f"Le retour au centre après {direction} a échoué.")

    attendre_fin_mouvement()
    print(
        "Test terminé. Comparez les huit mesures : la distance entre les deux "
        "points les plus éloignés doit être au maximum de 0,5 mm."
    )


Fat_Repetabilite_Coins = FAT_Répétabilité_Coins


def fat_precision_robot() -> None:
    """Visite les mêmes dix points aléatoires en mouvement linéaire puis joint."""
    pose_depart = (0, 0, Z_TEST, 0)
    points = [
        (random.uniform(-25, 25), random.uniform(-25, 25), Z_TEST, 0)
        for _ in range(10)
    ]
    _verifier_zone([pose_depart, *points], repere="robot")

    print("Points aléatoires générés dans la zone XY [-25, 25] mm :")
    for numero, point in enumerate(points, start=1):
        print(f"  {numero}: {point}")
    attendre_confirmation(
        "Vérifiez les points, le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )
    _aller_a(pose_depart, repere="robot")

    for numero, point in enumerate(points, start=1):
        print(f"Phase linéaire : déplacement vers le point {numero}/10.")
        mouvement_effectue = mouvementLineaire(
            depart=pose_depart,
            arrivee=point,
            vitesse_mm_s=100,
            acceleration_mm_s2=60,
            vitesse_bras_deg_s=60,
            acceleration_bras_deg_s2=60,
            vitesse_axe4_deg_s=60,
            acceleration_axe4_deg_s2=80,
            repere="robot",
        )
        if not mouvement_effectue:
            raise RuntimeError(
                f"Le déplacement linéaire vers le point {numero}/10 a échoué."
            )
        attendre_fin_mouvement()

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
            repere="robot",
        )
        if not mouvement_effectue:
            raise RuntimeError(
                f"Le déplacement articulaire vers le point {numero}/10 a échoué."
            )
        attendre_fin_mouvement()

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
    """Suit le parcours linéaire A → B → C → A sans demander de confirmation.

    Points [x, y, z, rz] dans le repère actif. Rend la main quand le robot est revenu en A.
    """
    pose_a, pose_b, pose_c = _verifier_zone((point_a, point_b, point_c))
    _aller_a(pose_a)
    resultat = deplacement_complet_lineaire((pose_a, pose_b, pose_c, pose_a))
    attendre_fin_mouvement()
    return resultat


def fat_joint(
    point_a: Iterable[float],
    point_b: Iterable[float],
    point_c: Iterable[float],
) -> bool:
    """Suit le parcours articulaire A → B → C → A sans demander de confirmation.

    Points [x, y, z, rz] dans le repère actif. Rend la main quand le robot est revenu en A.
    """
    pose_a, pose_b, pose_c = _verifier_zone((point_a, point_b, point_c))
    _aller_a(pose_a)
    resultat = deplacement_complet_joint((pose_a, pose_b, pose_c, pose_a))
    attendre_fin_mouvement()
    return resultat
