"""Fonctions de test du robot delta.
 
Les mouvements de fonctionrasp.py rendent la main dès leur lancement (le Teensy les met en file) :
on appelle attendre_fin_mouvement() avant chaque mesure et avant chaque lecture de position.
"""
 
from collections.abc import Iterable
import math
import random
 
import trajectoires4Axes
from fonctionrasp import *
from fonctionrasp import (
    _Z_MAX_MM,
    _Z_MIN_MM,
    _repere_choisi,  # aucune fonction publique ne donne le repère utilisateur gardé par le Teensy
    _verifier_acceleration_mm_s2,
    _verifier_limite_xy,
    _verifier_vitesse_mm_s,
    attendre_confirmation,
    deplacement_complet_joint,
    deplacement_complet_lineaire,
)
 
# Hauteur des tests (mm, repère robot : z = 0 est l'axe des moteurs, hors de portée). Les deux tests
# qui l'utilisent restent dans le repère robot, même si un repère utilisateur est actif.
Z_TEST = -350
 
# Zone d'action des tests : disque XY de 250 mm et z entre -490 et -300 mm dans le repère robot.
# Ces limites sont vérifiées pour TOUS les points du test avant le premier mouvement.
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
        try:
            _verifier_limite_xy(pose_robot, f"la pose {numero}")
        except ValueError as erreur:
            z = float(pose_robot[2])
            if not _Z_MIN_MM <= z <= _Z_MAX_MM:
                raise ValueError(
                    f"La pose {numero} {pose} est hors de la zone d'action : "
                    f"z = {z:.1f} mm, la limite est comprise entre "
                    f"{_Z_MIN_MM:g} et {_Z_MAX_MM:g} mm. Aucun mouvement n'a été lancé."
                ) from erreur
            raise ValueError(
                f"La pose {numero} {pose} est hors de la zone d'action : elle est à "
                f"{math.hypot(x, y):.1f} mm du point (0, 0) du repère robot, "
                f"la limite XY est {RAYON_ZONE_MM} mm inclus. Aucun mouvement n'a été lancé."
            ) from erreur
    return resultat
 
 
def _aller_a(
    pose: Iterable[float],
    repere: str | None = None,
) -> tuple[float, float, float, float]:
    """Amène le robot, d'où qu'il soit, à la pose de départ d'un test, et attend qu'il y soit.
 
    Retourne la position réellement lue sur le Teensy après le déplacement.
    """
    pose = tuple(pose)
    attendre_fin_mouvement()  # sinon getposition() lit une position en plein mouvement
    attendre_fin_mouvement()  # sinon getposition() lit une position en plein mouvement
    position = getposition(repere=repere)
    if math.dist(position[:3], pose[:3]) < 1:
        return position
    print(f"Déplacement vers le départ du test : {pose}.")
    mouvement_effectue = mouvementJoint(
        depart=position,
        arrivee=pose,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere=repere,
    )
    if not mouvement_effectue:
        raise RuntimeError(f"Le déplacement vers la pose de départ {pose} a échoué.")
    attendre_fin_mouvement()
    return getposition(repere=repere)
 
 
def _deplacer_lineaire_test(
    depart: Iterable[float],
    arrivee: Iterable[float],
    message_erreur: str,
) -> None:
    """Lance un segment linéaire de test avec les paramètres communs."""
    mouvement_effectue = mouvementLineaire(
        depart=depart,
        arrivee=arrivee,
        vitesse_mm_s=100,
        acceleration_mm_s2=60,
        vitesse_bras_deg_s=60,
        acceleration_bras_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    )
    if not mouvement_effectue:
        raise RuntimeError(message_erreur)


def FAT_Répétabilité_Coins() -> None:
    """Teste huit déplacements vers les quatre points, avec pause à chaque point."""
    homing()
    pose_centre = (0, 0, -480, 0)
    poses_cardinales = {
        "Nord": (0, 249, -480, 0),
        "Sud": (170, 170, -480, 0),
        "Ouest": (0, -249, -480, 0),
        "Est": (-170, -170, -480, 0),
    }
    sequence = ("Nord", "Sud", "Est", "Ouest", "Est", "Sud", "Nord", "Ouest")
    _verifier_zone([pose_centre, *poses_cardinales.values()], repere="robot")
 
    attendre_confirmation(
        "Vérifiez le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )
    position_depart = _aller_a(pose_centre, repere="robot")
 
    for numero, direction in enumerate(sequence, start=1):
        point = poses_cardinales[direction]
        print(f"Essai {numero}/8 : déplacement au point {direction}.")
        _deplacer_lineaire_test(
            position_depart,
            point,
            f"Le mouvement vers {direction} n'a pas été effectué.",
        )
        attendre_fin_mouvement()
        position_depart = getposition(repere="robot")
 
        attendre_confirmation(
            f"Essai {numero}/8 au point {direction} : prenez et notez la mesure, "
            "puis tapez yes pour revenir au centre."
        )
 
        _deplacer_lineaire_test(
            position_depart,
            pose_centre,
            f"Le retour au centre après {direction} a échoué.",
        )
        attendre_fin_mouvement()
        position_depart = getposition(repere="robot")
 
    attendre_fin_mouvement()
    print(
        "Test terminé. Comparez les huit mesures : la distance entre les deux "
        "points les plus éloignés doit être au maximum de 0,5 mm."
    )
 
 
Fat_Repetabilite_Coins = FAT_Répétabilité_Coins
 
 
def FAT_Vitesse_Pince() -> None:
    """Ouvre puis ferme la pince pour vérifier les temps sur une vidéo."""
    attendre_confirmation(
        "Placez le robot en position initiale et préparez la vidéo au ralenti. "
        "Tapez yes pour ouvrir puis fermer la pince."
    )
    print("Ouverture de la pince.")
    ouvrirpince()
    attendre_confirmation()
    print("Fermeture de la pince.")
    fermerpince()
    print(
        "Vérifiez sur la vidéo que l'ouverture et la fermeture de la pince "
        "durent chacune moins d'une seconde."
    )


def FAT_Vitesse_Robot() -> None:
    """Teste la vitesse linéaire et l'accélération maximales sur un trajet de 250 mm."""
    pose_gauche = (-125, 0, -450, 0)
    pose_droite = (125, 0, -450, 0)
    _verifier_zone((pose_gauche, pose_droite), repere="robot")

    attendre_confirmation(
        "Affichez les courbes de vitesse et d'accélération des encodeurs sur l'interface. "
        "Vérifiez que la zone de déplacement de X = -125 à X = +125 mm est dégagée. "
        "Tapez yes pour lancer le test."
    )
    position_depart = _aller_a(pose_gauche, repere="robot")

    print("Déplacement linéaire de 250 mm de gauche à droite.")
    if not mouvementLineaire(
        depart=position_depart,
        arrivee=pose_droite,
        vitesse_mm_s=250,
        acceleration_mm_s2=1000,
        vitesse_bras_deg_s=60,
        acceleration_bras_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    ):
        raise RuntimeError("Le déplacement de 250 mm n'a pas été effectué.")
    attendre_fin_mouvement()

    mesures = []
    for nom, unite in (
        ("Vitesse maximale observée", "mm/s"),
        ("Accélération maximale observée", "mm/s²"),
        ("Durée mesurée du déplacement", "s"),
    ):
        saisie = input(f"{nom} sur les courbes ({unite}) : ").strip().replace(",", ".")
        try:
            valeur = float(saisie)
        except ValueError as erreur:
            raise ValueError(f"{nom} doit être un nombre.") from erreur
        if not math.isfinite(valeur) or valeur < 0:
            raise ValueError(f"{nom} doit être un nombre positif et fini.")
        mesures.append(valeur)

    vitesse_mesuree, acceleration_mesuree, duree_mesuree = mesures
    conforme = (
        vitesse_mesuree <= 250
        and acceleration_mesuree <= 1000
        and duree_mesuree >= 1.25
    )
    print(
        "VALIDÉ — les limites de vitesse et d'accélération sont respectées, "
        "et le trajet dure au moins 1,25 s."
        if conforme
        else "NON VALIDÉ — au moins une limite de vitesse, d'accélération ou de durée n'est pas respectée."
    )


def FAT_Aller_Retour() -> None:
    """Répète des trajets A-B-A avec vitesse et accélération choisies à chaque segment."""
    point_a = (100, 100, -450, 0)
    point_b = (-100, -100, -450, 0)
    _verifier_zone((point_a, point_b), repere="robot")

    def lire_nombre(message: str) -> float:
        saisie = input(message).strip().replace(",", ".")
        try:
            return float(saisie)
        except ValueError as erreur:
            raise ValueError("La valeur saisie doit être un nombre.") from erreur

    attendre_confirmation(
        "Affichez les courbes de vitesse et d'accélération des encodeurs. "
        "Vérifiez que le trajet entre A=(100, 100, -350) et B=(-100, -100, -350) "
        "est dégagé. Tapez yes pour lancer les allers-retours."
    )
    position_depart = _aller_a(point_a, repere="robot")

    while True:
        for nom, arrivee in (
            ("A vers B", point_b),
            ("B vers A", point_a),
        ):
            vitesse_mm_s = _verifier_vitesse_mm_s(
                lire_nombre(f"Vitesse pour {nom} (1 à 250 mm/s) : ")
            )
            acceleration_mm_s2 = _verifier_acceleration_mm_s2(
                lire_nombre(f"Accélération pour {nom} (1 à 1000 mm/s²) : ")
            )
            print(
                f"Déplacement {nom} à {vitesse_mm_s:g} mm/s et "
                f"{acceleration_mm_s2:g} mm/s²."
            )
            if not mouvementLineaire(
                depart=position_depart,
                arrivee=arrivee,
                vitesse_mm_s=vitesse_mm_s,
                acceleration_mm_s2=acceleration_mm_s2,
                vitesse_bras_deg_s=60,
                acceleration_bras_deg_s2=60,
                vitesse_axe4_deg_s=60,
                acceleration_axe4_deg_s2=80,
                repere="robot",
            ):
                raise RuntimeError(f"Le déplacement {nom} n'a pas été effectué.")
            attendre_fin_mouvement()
            position_depart = getposition(repere="robot")

        reponse = input(
            "Modifier les paramètres et refaire un aller-retour ? Tapez yes ou no : "
        ).strip().casefold()
        if reponse in {"yes", "y", "oui", "o"}:
            continue
        if reponse in {"no", "n", "non"}:
            break
        raise ValueError("Répondez yes/oui pour continuer ou no/non pour terminer.")

    print("Test aller-retour terminé.")


def FAT_Angle_Pince() -> None:
    """Fait parcourir 350 degrés à l'axe 4 puis vérifie l'angle mesuré."""
    attendre_confirmation(
        "Placez le robot en position initiale, avec l'axe 4 à 0 degré. "
        "Montez le pointeur et préparez la surface de mesure. Tapez yes pour lancer le test."
    )
    attendre_fin_mouvement()
    position_depart = getposition(repere="robot")
    x, y, z, _ = position_depart
    pose_minimale = (x, y, z, -175)
    pose_maximale = (x, y, z, 175)

    print("Déplacement de l'axe 4 vers -175 degrés.")
    if not mouvementJoint(
        depart=position_depart,
        arrivee=pose_minimale,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    ):
        raise RuntimeError("Le déplacement de l'axe 4 vers -175 degrés a échoué.")
    attendre_fin_mouvement()
    position_depart = getposition(repere="robot")

    print("Rotation de l'axe 4 de -175 à +175 degrés.")
    if not mouvementJoint(
        depart=position_depart,
        arrivee=pose_maximale,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    ):
        raise RuntimeError("La rotation de l'axe 4 jusqu'à +175 degrés a échoué.")
    attendre_fin_mouvement()
    attendre_confirmation()
    mesure = input("Entrez l'angle total mesuré sur l'arc, en degrés : ").strip().replace(",", ".")
    try:
        angle_mesure = float(mesure)
    except ValueError as erreur:
        raise ValueError("La mesure doit être un nombre de degrés.") from erreur
    if not math.isfinite(angle_mesure) or angle_mesure < 0:
        raise ValueError("La mesure doit être un nombre positif et fini de degrés.")

    if angle_mesure >= 350:
        print(f"VALIDÉ — rotation mesurée : {angle_mesure:.1f} degrés (minimum : 350 degrés).")
    else:
        print(f"NON VALIDÉ — rotation mesurée : {angle_mesure:.1f} degrés (minimum : 350 degrés).")


def FAT_Précision_Pince() -> None:
    """Teste les angles de rotation du préhenseur et leur précision mesurée."""
    angles_cibles = (-150, -100, -50, 0, 50, 100, 150)
    attendre_confirmation(
        "Placez le robot en position initiale, avec l'axe 4 à 0 degré. "
        "Installez la plaque de traçage. Tapez yes pour lancer le test."
    )
    attendre_fin_mouvement()
    pose_depart = getposition(repere="robot")
    x, y, z, _ = pose_depart

    for angle in angles_cibles:
        pose_arrivee = (x, y, z, angle)
        print(f"Déplacement de l'axe 4 vers {angle:+d} degrés.")
        if not mouvementJoint(
            depart=pose_depart,
            arrivee=pose_arrivee,
            vitesse_moteurs_deg_s=60,
            acceleration_moteurs_deg_s2=60,
            vitesse_axe4_deg_s=60,
            acceleration_axe4_deg_s2=80,
            repere="robot",
        ):
            raise RuntimeError(f"Le déplacement de l'axe 4 vers {angle:+d} degrés a échoué.")
        attendre_fin_mouvement()
        pose_depart = getposition(repere="robot")
        attendre_confirmation(
            f"Tracez la ligne correspondant à {angle:+d} degrés, puis tapez yes "
            "pour passer à l'angle suivant."
        )

    mesures_valides = True
    for angle_cible in angles_cibles:
        saisie = input(
            f"Entrez l'angle signé mesuré pour la ligne {angle_cible:+d} degrés : "
        ).strip().replace(",", ".")
        try:
            angle_mesure = float(saisie)
        except ValueError as erreur:
            raise ValueError("Chaque mesure doit être un nombre de degrés.") from erreur
        if not math.isfinite(angle_mesure):
            raise ValueError("Chaque mesure doit être un nombre fini de degrés.")

        erreur_mesure = abs(angle_mesure - angle_cible)
        valide = erreur_mesure <= 2
        mesures_valides = mesures_valides and valide
        resultat = "VALIDÉ" if valide else "NON VALIDÉ"
        print(
            f"{angle_cible:+d} degrés : mesuré {angle_mesure:+.1f} degrés, "
            f"écart {erreur_mesure:.1f} degrés — {resultat}."
        )

    print(
        "VALIDÉ — tous les angles sont dans la tolérance de ±2 degrés."
        if mesures_valides
        else "NON VALIDÉ — au moins un angle dépasse la tolérance de ±2 degrés."
    )


def FAT_Soulever_Charge() -> None:
    """Saisit le cube puis le lève jusqu'à 125 mm sans dépasser z = -300 mm."""
    pose_saisie = (0, 0, -460, 0)
    attendre_confirmation(
        "Placez le cube à la pose de saisie (0, 0, -400, 0) dans le repère robot. "
        "Vérifiez que le robot est en position initiale et que le trajet direct est dégagé. "
        "Tapez yes pour ouvrir la pince et commencer."
    )

    ouvrirpince()
    pose_depart = getposition(repere="robot")
    if not mouvementJoint(
        depart=pose_depart,
        arrivee=pose_saisie,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    ):
        raise RuntimeError("Le déplacement vers la pose de saisie du cube a échoué.")
    attendre_fin_mouvement()
    attendre_confirmation()
    fermerpince()
    pose_depart = getposition(repere="robot")
    hauteur_levee = 125
    if hauteur_levee <= 0:
        raise ValueError(
            "Impossible de lever la charge tout en restant dans la zone z "
            f"comprise entre {_Z_MIN_MM:g} et {_Z_MAX_MM:g} mm."
        )
    pose_levee = (
        pose_depart[0],
        pose_depart[1],
        pose_depart[2] + hauteur_levee,
        pose_depart[3],
    )
    if not mouvementJoint(
        depart=pose_depart,
        arrivee=pose_levee,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    ):
        raise RuntimeError("Le levage de la charge a échoué.")
    attendre_fin_mouvement()
    ouvrirpince()
    print(f"Levage terminé : {hauteur_levee:g} mm.")


def fat_precision_robot() -> None:
    """Visite les mêmes dix points aléatoires en mouvement linéaire puis joint."""
    pose_depart = (0, 0, -491, 0)
    points = [
        (random.uniform(-100, 100), random.uniform(-100, 100), -401, 0)
        for _ in range(10)
    ]
    _verifier_zone([pose_depart, *points], repere="robot")
 
    print("Points aléatoires générés dans la zone XY [-250, 250] mm :")
    for numero, point in enumerate(points, start=1):
        print(f"  {numero}: {point}")
    attendre_confirmation(
        "Vérifiez les points, le montage du pointeur et la zone de travail. "
        "Tapez yes pour lancer le test."
    )
    pose_depart = _aller_a(pose_depart, repere="robot")
 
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
        pose_depart = getposition(repere="robot")
        mouvement_point_lineaire_z(-98,vitesse_mm_s=100)
        attendre_confirmation()
        mouvement_point_lineaire_z(98,vitesse_mm_s=100)
        attendre_confirmation(
            f"Phase linéaire, point {numero}/10 : prenez la mesure puis tapez yes."
        )
 
    attendre_confirmation(
        "La série linéaire est terminée. Tapez yes pour lancer la série "
        "articulaire sur les mêmes points."
    )
 
    for numero, point in enumerate(points, start=1):
        print(f"Phase articulaire : déplacement vers le point {numero}/10.")
        mouvement_effectue = mouvementJoint(
            depart=pose_depart,
            arrivee=point,
            vitesse_moteurs_deg_s=60,
            acceleration_moteurs_deg_s2=60,
            vitesse_axe4_deg_s=60,
            acceleration_axe4_deg_s2=80,
            repere="robot",
        )
        if not mouvement_effectue:
            raise RuntimeError(
                f"Le déplacement articulaire vers le point {numero}/10 a échoué."
            )
        attendre_fin_mouvement()
        pose_depart = getposition(repere="robot")
 
        attendre_confirmation(
            f"Phase articulaire, point {numero}/10 : prenez la mesure puis tapez yes."
        )
 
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
    position_depart = _aller_a(pose_a)
    resultat = deplacement_complet_lineaire((position_depart, pose_b, pose_c, pose_a))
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
    position_depart = _aller_a(pose_a)
    resultat = deplacement_complet_joint((position_depart, pose_b, pose_c, pose_a))
    attendre_fin_mouvement()
    return resultat
 