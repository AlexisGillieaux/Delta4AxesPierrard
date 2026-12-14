"""Teste les commandes de fonctionrasp et Fonctions_Test."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "Coords"))   # fonctionrasp, Fonctions_Test

import fonctionrasp as rasp
import Fonctions_Test as tests


COMMANDES_RASP = (
    "protocole_raspberry_teensy",
    "protocole_rasperry_teensy",
    "envoie_matrice",
    "fin_communication",
    "homing",
    "attendre_fin_mouvement",
    "start",
    "stop",
    "set_homing",
    "getposition",
    "creer_repere_utilisateur",
    "utiliser_repere",
    "repere_actif",
    "mouvementJoint",
    "mouvement_point_joint",
    "mouvementLineaire",
    "mouvement_point_lineaire",
    "mouvement_point_joint_x",
    "mouvement_point_joint_y",
    "mouvement_point_joint_z",
    "mouvement_point_joint_axe4",
    "mouvement_point_lineaire_x",
    "mouvement_point_lineaire_y",
    "mouvement_point_lineaire_z",
    "mouvement_point_lineaire_axe4",
    "ouvrirpince",
    "fermerpince",
    "desalimenter_servos",
    "alimenter_servos",
    "attendre_confirmation",
    "deplacement_complet_lineaire",
    "deplacement_complet_joint",
)

TESTS_ROBOT = (
    "FAT_Répétabilité_Coins",
    "Fat_Repetabilite_Coins",
    "FAT_Vitesse_Pince",
    "FAT_Vitesse_Robot",
    "FAT_Aller_Retour",
    "FAT_Angle_Pince",
    "FAT_Précision_Pince",
    "FAT_Soulever_Charge",
    "fat_precision_robot",
    "fat_linear",
    "fat_joint",
)


def lire_nombre(message: str, defaut: float | None = None) -> float:
    suffixe = f" [{defaut}]" if defaut is not None else ""
    saisie = input(f"{message}{suffixe} : ").strip().replace(",", ".")
    if not saisie and defaut is not None:
        return defaut
    try:
        valeur = float(saisie)
    except ValueError as erreur:
        raise ValueError("Saisissez un nombre valide.") from erreur
    if not math.isfinite(valeur):
        raise ValueError("Le nombre doit être fini.")
    return valeur


def lire_pose(message: str = "Pose [x y z rz] en mm et degrés") -> tuple[float, ...]:
    valeurs = tuple(lire_nombre(f"{message}, composante {i}") for i in range(1, 5))
    return valeurs


def lire_vecteur(message: str, nombre: int) -> tuple[float, ...]:
    return tuple(lire_nombre(f"{message}, composante {i}") for i in range(1, nombre + 1))


def lire_matrice() -> list[tuple[float, ...]]:
    print("Saisissez une pose [x y z rz] par ligne; une ligne vide termine la saisie.")
    poses = []
    while True:
        saisie = input(f"Pose {len(poses) + 1} : ").strip()
        if not saisie:
            break
        try:
            pose = tuple(float(valeur.replace(",", ".")) for valeur in saisie.split())
        except ValueError as erreur:
            raise ValueError("Saisissez quatre nombres séparés par des espaces.") from erreur
        if len(pose) != 4 or not all(math.isfinite(valeur) for valeur in pose):
            raise ValueError("Chaque pose doit contenir quatre nombres finis : x y z rz.")
        poses.append(pose)
    if len(poses) < 2:
        raise ValueError("Saisissez au moins deux poses.")
    return poses


def executer_commande(nom: str) -> object:
    fonction = getattr(rasp, nom)

    if nom in {
        "protocole_raspberry_teensy",
        "protocole_rasperry_teensy",
        "fin_communication",
        "homing",
        "attendre_fin_mouvement",
        "start",
        "stop",
        "getposition",
        "repere_actif",
    }:
        return fonction()
    if nom == "set_homing":
        return fonction(*lire_vecteur("Centre de homing [x y z alpha]", 4))
    if nom == "creer_repere_utilisateur":
        return fonction(
            lire_vecteur("Origine du repère [x y z]", 3),
            lire_vecteur("Point sur l'axe X [x y z]", 3),
        )
    if nom == "utiliser_repere":
        repere = input("Repère à activer (robot/utilisateur) : ").strip()
        return fonction(repere)
    if nom == "envoie_matrice":
        print("Saisissez les angles moteurs et la durée en ms, séparés par des espaces.")
        points = []
        while True:
            saisie = input(f"Point {len(points) + 1} (vide pour terminer) : ").strip()
            if not saisie:
                break
            try:
                point = tuple(int(valeur) for valeur in saisie.split())
            except ValueError as erreur:
                raise ValueError("Saisissez cinq entiers séparés par des espaces.") from erreur
            if len(point) != 5:
                raise ValueError("Chaque point doit contenir cinq entiers.")
            points.append(point)
        if not points:
            raise ValueError("Saisissez au moins un point.")
        return fonction(points)
    if nom == "mouvementJoint":
        return fonction(
            depart=lire_pose("Pose de départ [x y z rz]"),
            arrivee=lire_pose("Pose d'arrivée [x y z rz]"),
            vitesse_moteurs_deg_s=lire_nombre("Vitesse moteurs (deg/s)", 10),
            acceleration_moteurs_deg_s2=lire_nombre("Accélération moteurs (deg/s²)", 10),
            vitesse_axe4_deg_s=lire_nombre("Vitesse axe 4 (deg/s)", 10),
            acceleration_axe4_deg_s2=lire_nombre("Accélération axe 4 (deg/s²)", 10),
        )
    if nom == "mouvementLineaire":
        return fonction(
            depart=lire_pose("Pose de départ [x y z rz]"),
            arrivee=lire_pose("Pose d'arrivée [x y z rz]"),
            vitesse_mm_s=lire_nombre("Vitesse linéaire (mm/s)", 10),
            acceleration_mm_s2=lire_nombre("Accélération linéaire (mm/s²)", 10),
            vitesse_bras_deg_s=lire_nombre("Vitesse des bras (deg/s)", 10),
            acceleration_bras_deg_s2=lire_nombre("Accélération des bras (deg/s²)", 10),
            vitesse_axe4_deg_s=lire_nombre("Vitesse axe 4 (deg/s)", 10),
            acceleration_axe4_deg_s2=lire_nombre("Accélération axe 4 (deg/s²)", 10),
        )
    if nom in {"mouvement_point_joint", "mouvement_point_lineaire"}:
        point = lire_pose("Cible [x y z rz]")
        if nom == "mouvement_point_lineaire":
            return fonction(point, vitesse_mm_s=lire_nombre("Vitesse (mm/s)", 10))
        return fonction(point)
    if nom in {"mouvement_point_joint_axe4", "mouvement_point_lineaire_axe4"}:
        return fonction(lire_nombre("Rotation relative de l'axe 4 (degrés)", 1))
    if nom.startswith("mouvement_point_joint_"):
        return fonction(lire_nombre("Déplacement relatif (mm)", 1))
    if nom.startswith("mouvement_point_lineaire_"):
        return fonction(
            lire_nombre("Déplacement relatif (mm)", 1),
            vitesse_mm_s=lire_nombre("Vitesse (mm/s)", 10),
        )
    if nom in {"ouvrirpince", "fermerpince"}:
        try:
            pourcentage = int(input("Pourcentage de pince (0 à 100) [10] : ") or "10")
        except ValueError as erreur:
            raise ValueError("Le pourcentage doit être un entier de 0 à 100.") from erreur
        return fonction(pourcentage=pourcentage)
    if nom in {"desalimenter_servos", "alimenter_servos"}:
        return fonction(input("Moteur (tous, pince, axe4) [tous] : ").strip() or "tous")
    if nom == "attendre_confirmation":
        return fonction(input("Message à afficher : "))
    if nom in {"deplacement_complet_lineaire", "deplacement_complet_joint"}:
        return fonction(lire_matrice())
    raise ValueError(f"Commande non configurée : {nom}")


def executer_test(nom: str) -> object:
    fonction = getattr(tests, nom)
    if nom in {"fat_linear", "fat_joint"}:
        return fonction(
            lire_pose("Point A [x y z rz]"),
            lire_pose("Point B [x y z rz]"),
            lire_pose("Point C [x y z rz]"),
        )
    return fonction()


def executer_tout() -> None:
    sequence = [("rasp", "start")]
    sequence.extend(
        ("rasp", nom)
        for nom in COMMANDES_RASP
        if nom not in {"start", "stop"}
    )
    sequence.extend(("test", nom) for nom in TESTS_ROBOT)
    sequence.append(("rasp", "stop"))

    print(
        f"\nLa séquence complète contient {len(sequence)} commandes/tests, "
        "dont des mouvements prédéfinis du robot."
    )
    if input("Pour commencer, tapez OUI : ").strip() != "OUI":
        print("Séquence annulée.")
        return

    for numero, (categorie, nom) in enumerate(sequence, start=1):
        print(f"\nÉtape {numero}/{len(sequence)} : {nom}")
        if input("Pour exécuter cette étape, tapez OUI : ").strip() != "OUI":
            print("Séquence interrompue par l'opérateur.")
            return
        resultat = executer_commande(nom) if categorie == "rasp" else executer_test(nom)
        print(f"Résultat : {resultat}")


def choisir(titre: str, options: tuple[str, ...]) -> str | None:
    print(f"\n{titre}")
    for numero, nom in enumerate(options, start=1):
        print(f"{numero:2}. {nom}")
    print(" 0. Retour / quitter")
    saisie = input("Choix : ").strip()
    if saisie == "0":
        return None
    try:
        index = int(saisie)
    except ValueError:
        print("Choix invalide.")
        return ""
    if not 1 <= index <= len(options):
        print("Choix invalide.")
        return ""
    return options[index - 1]


def main() -> None:
    print(
        "Les commandes de mouvement peuvent déplacer le robot.\n"
        "Dégagez la zone, gardez l'arrêt d'urgence accessible et vérifiez les "
        "poses avant chaque essai."
    )
    categories = (
        "Commandes fonctionrasp",
        "Tests Fonctions_Test",
        "Lancer toute la séquence (start ... stop)",
    )
    while True:
        categorie = choisir("Que voulez-vous tester ?", categories)
        if categorie is None:
            return
        if not categorie:
            continue
        if categorie == categories[2]:
            executer_tout()
            continue
        options = COMMANDES_RASP if categorie == categories[0] else TESTS_ROBOT
        nom = choisir(categorie, options)
        if nom is None:
            continue
        if not nom:
            continue
        print(f"\nSélection : {nom}")
        if input("Confirmez l'exécution en tapant OUI : ").strip() != "OUI":
            print("Action annulée.")
            continue
        resultat = (
            executer_commande(nom)
            if categorie == categories[0]
            else executer_test(nom)
        )
        print(f"Résultat : {resultat}")


if __name__ == "__main__":
    if sys.argv[1:] == ["--tout"]:
        executer_tout()
    else:
        main()
