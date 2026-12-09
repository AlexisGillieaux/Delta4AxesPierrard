"""Terminal UART autonome pour le firmware teensy41_mouvements_uart.

Dépendances Python : numpy et pyserial.
"""

import argparse
import math
from math import sqrt
import sys
import time

import numpy as np
import serial


DEBIT = 115200
TIMEOUT_S = 60.0
POSE_DEPART = (0.0, 0.0, -300.0)
NB_MOTEURS = 2
NB_SEGMENTS = 16
V_MAX_DEG_S = 60.0
A_MAX_DEG_S2 = 120.0
V_MAX_MM_S = 200.0
A_MAX_MM_S2 = 600.0
MAX_ECHANTILLONS = 2_000_000

# Géométrie et cinématique reprises de DeltaCoord_fixed (1).py.
R_BASE = 200                    # Rayon du cercle sur lequel sont les moteurs
W_BASE = R_BASE / 2             # Rayon de la base du triangle équilatéral formé par les moteurs
S_BASE = R_BASE * 3 / sqrt(3)   # Côté du triangle équilatéral inscrit dans ce cercle
R_PLAT = 40                     # Rayon de la plateforme (distance du centre à un point d'attache)
W_PLAT = R_PLAT / 2             # Rayon de la base du triangle équilatéral formé par les points d'attache
S_PLAT = R_PLAT * 3 / sqrt(3)   # Côté du triangle équilatéral inscrit dans le cercle de la plateforme
L_BRAS = 200                    # Longueur des bras moteurs
L_BARRE = 430                   # Longueur des bras parallèles (extrémité du bras moteur -> point d'attache)


def rotate(x, y, angle_deg):
    """Rotation compatible avec arrays numpy et scalaires"""
    a = np.radians(angle_deg)
    return x*np.cos(a) - y*np.sin(a),  x*np.sin(a) + y*np.cos(a)


def solve_one_arm(xr, yr, z, wB, rP, L, l):
    """Résout pour un bras dont la direction est l'axe Y local
    Fonctionne avec des scalaires et arrays numpy. Retourne NaN si le point est hors de portée.

    tan(θ/2) = (-F - √disc) / (G - E). Sous la base (z < 0, donc F < 0), on calcule la forme
    équivalente (G + E) / (√disc - F) : son dénominateur est toujours > 0, alors que la
    première donne 0/0 (NaN) pour les poses atteignables où G = E.
    Pour z >= 0, si G = E, θ vaut -180° ou NaN, hors de toute plage physique."""
    xr, yr, z = (np.asarray(v, dtype=float) for v in (xr, yr, z))
    a = wB - rP
    E = 2*L*(yr + a)
    F = 2*L*z
    G = xr**2 + yr**2 + z**2 + a**2 + L**2 + 2*a*yr - l**2
    disc = E**2 + F**2 - G**2

    with np.errstate(invalid="ignore", divide="ignore"):
        racine = np.sqrt(disc)
        t_minus = np.where(F < 0, (G + E) / (racine - F), (-F - racine) / (G - E))
    t_minus = np.where(disc < 0, np.nan, t_minus)
    return np.degrees(2*np.arctan(t_minus))


def DeltaInverse(coordinates):
    """
    Calcule l'inverse cinématique pour un robot Delta.

    Paramètres:
    -----------
    coordinates : array numpy de shape (n, 3)
        Chaque ligne contient les coordonnées [x, y, z] d'un point

    Retour:
    -------
    array numpy de shape (n, 3)
        Chaque ligne contient les angles [t1, t2, t3] des trois moteurs.
        Une ligne vaut NaN si le point est hors de portée. Si la forme de
        coordinates est invalide, retourne [[NaN, NaN, NaN]].
    """
    # Convertir en array numpy si nécessaire
    coords = np.atleast_2d(np.array(coordinates, dtype=float))

    # Vérifier la forme
    if (coords.ndim != 2) | (coords.shape[1] != 3):
        return np.array([[np.nan, np.nan, np.nan]])

    x = coords[:, 0]
    y = coords[:, 1]
    z = coords[:, 2]

    # Bras 1 : pas de rotation
    x1, y1 = rotate(x, y, 0)
    t1 = solve_one_arm(x1, y1, z, W_BASE, R_PLAT, L_BRAS, L_BARRE)

    # Bras 2 : rotation de -120°
    x2, y2 = rotate(x, y, -120)
    t2 = solve_one_arm(x2, y2, z, W_BASE, R_PLAT, L_BRAS, L_BARRE)

    # Bras 3 : rotation de +120°
    x3, y3 = rotate(x, y, 120)
    t3 = solve_one_arm(x3, y3, z, W_BASE, R_PLAT, L_BRAS, L_BARRE)

    # Retourner un array de shape (n, 3)
    return np.column_stack((t1, t2, t3))


def DeltaForward(angles):
    """
    Calcule la cinématique directe pour un robot Delta.
    Fonctionne complètement vectorisé avec les arrays numpy.

    Paramètres:
    -----------
    angles : array numpy de shape (n, 3)
        Chaque ligne contient les angles [t1, t2, t3] des trois moteurs (en degrés)

    Retour:
    -------
    array numpy de shape (n, 3)
        Chaque ligne contient les coordonnées [x, y, z] de la plateforme
        (solution avec la plateforme sous les moteurs). Une ligne vaut NaN si les
        angles ne correspondent à aucune position (les barres ne peuvent pas se
        fermer sur la plateforme). Si la forme de angles est invalide, retourne
        [[NaN, NaN, NaN]].
    """
    np_angles = np.atleast_2d(np.array(angles, dtype=float))

    # Vérifier la forme
    if (np_angles.ndim != 2) | (np_angles.shape[1] != 3):
        return np.array([[np.nan, np.nan, np.nan]])

    t1_rad = np.radians(np_angles[:, 0])
    t2_rad = np.radians(np_angles[:, 1])
    t3_rad = np.radians(np_angles[:, 2])

    # Centres des trois sphères : extrémités des bras moteurs, décalées de l'attache
    # des barres sur la plateforme (le point cherché est à L_BARRE de chacun)
    A1 = np.column_stack((np.zeros_like(t1_rad), -W_BASE - L_BRAS*np.cos(t1_rad) + R_PLAT, -L_BRAS*np.sin(t1_rad)))
    A2 = np.column_stack(((sqrt(3)/2)*(W_BASE + L_BRAS*np.cos(t2_rad)) - S_PLAT/2, (1/2)*(W_BASE + L_BRAS*np.cos(t2_rad)) - W_PLAT, -L_BRAS*np.sin(t2_rad)))
    A3 = np.column_stack((-(sqrt(3)/2)*(W_BASE + L_BRAS*np.cos(t3_rad)) + S_PLAT/2, (1/2)*(W_BASE + L_BRAS*np.cos(t3_rad)) - W_PLAT, -L_BRAS*np.sin(t3_rad)))

    # Les trois sphères de rayon L_BARRE centrées sur A1, A2 et A3 se coupent en
    # deux points, symétriques par rapport au plan (A1, A2, A3). On les obtient par
    # trilatération, dans le repère (ex, ey, ez) lié aux trois centres :
    #   ex : de A1 vers A2,  ey : dans le plan des centres, perpendiculaire à ex,
    #   ez : normale au plan.
    # Aucune division par une différence de hauteur des centres : la méthode est
    # valable pour toutes les configurations, y compris quand deux moteurs (plans
    # de symétrie du robot) ou les trois ont le même angle.
    # Si les sphères ne se coupent pas (ou si les centres sont alignés), le
    # résultat est NaN.
    with np.errstate(invalid="ignore", divide="ignore"):
        v12 = A2 - A1
        v13 = A3 - A1
        d = np.linalg.norm(v12, axis=1)                    # |A1A2|
        ex = v12 / d[:, None]
        i = np.sum(ex * v13, axis=1)                       # composante de A1A3 sur ex
        ey = v13 - i[:, None] * ex
        j = np.linalg.norm(ey, axis=1)                     # composante de A1A3 sur ey
        ey = ey / j[:, None]
        ez = np.cross(ex, ey)

        # Dans ce repère, A1 = (0, 0), A2 = (d, 0), A3 = (i, j)
        xl = d / 2.0
        yl = (i**2 + j**2 - 2.0*i*xl) / (2.0*j)
        zl = np.sqrt(L_BARRE**2 - xl**2 - yl**2)           # NaN si pas d'intersection

        base_pts = A1 + xl[:, None]*ex + yl[:, None]*ey
        p_plus = base_pts + zl[:, None]*ez
        p_moins = base_pts - zl[:, None]*ez

    # Choisir la solution avec z le plus bas (plateforme en dessous des moteurs)
    mask_plus = p_plus[:, 2] < p_moins[:, 2]
    return np.where(mask_plus[:, None], p_plus, p_moins)


# Calculs de profils repris de trajectoires4Axes.py.

def _verifier_chemin_articulaire(angles, tolerance_deg=1e-3):
    """Lève une ValueError si une configuration des bras d'un chemin articulaire est impossible.

    Une trajectoire interpolée dans l'espace articulaire n'est sûre qu'aux
    extrémités : rien ne garantit que les points intermédiaires correspondent
    à une pose réelle du robot. Chaque configuration [θ1, θ2, θ3] est donc
    passée en cinématique directe puis inverse. Elle est refusée si le retour
    par la cinématique inverse ne redonne pas les mêmes angles (à tolerance_deg
    près) : pas de solution directe (les barres ne peuvent pas se fermer sur le
    plateau), autre mode d'assemblage ou configuration singulière.
    Seuls les 3 moteurs des bras sont concernés : θ4 est indépendant de XYZ.
    """
    q = angles[:, :3]
    xyz = np.asarray(DeltaForward(q)).reshape(-1, 3)
    retour = np.asarray(DeltaInverse(xyz)).reshape(-1, 3)
    valides = (np.abs(retour - q) <= tolerance_deg).all(axis=1)    # un NaN compte comme invalide
    invalides = ~valides
    if invalides.any():
        i = int(np.flatnonzero(invalides)[0])
        raise ValueError(
            f"Configuration des bras impossible sur le chemin articulaire : "
            f"angles {np.round(angles[i], 2)} (point {i} de la trajectoire)"
        )


def _verifier_nb_echantillons(n):
    """Lève une ValueError si une trajectoire dépasserait MAX_ECHANTILLONS points."""
    if n > MAX_ECHANTILLONS:
        raise ValueError(
            f"Trajectoire de {n:.3g} points (maximum {MAX_ECHANTILLONS}) : "
            f"augmenter le pas (dt, stepsmm, stepsdeg, deg_per_step) ou raccourcir le mouvement"
        )


def _temps_min_trapeze(d, v_max, a_max):
    """Temps minimal pour parcourir la distance d avec v_max et a_max.

    Fonctionne avec des scalaires ou des arrays (un élément par moteur).
    """
    d = np.asarray(d, dtype=float)
    v_max = np.asarray(v_max, dtype=float)
    a_max = np.asarray(a_max, dtype=float)

    t_triangle = 2.0 * np.sqrt(d / a_max)           # n'atteint pas v_max
    t_trapeze = d / v_max + v_max / a_max            # accél + croisière + décél
    t = np.where(v_max**2 / a_max > d, t_triangle, t_trapeze)
    return np.where(d <= 0.0, 0.0, t)


def _profil_trapeze(t, d, T, a):
    """Position s(t) d'un profil trapézoïdal qui parcourt d en exactement T secondes.

    L'accélération a est gardée et la vitesse de croisière est réduite pour finir
    à T. Il faut T >= temps minimal du mouvement, ce qui garantit que la vitesse
    de croisière reste sous v_max.

    Le pic de vitesse v vérifie d = v*T - v²/a, soit v² - a*T*v + a*d = 0.
    """
    t = np.clip(np.asarray(t, dtype=float), 0.0, T)
    if d <= 0.0 or T <= 0.0:
        return np.zeros_like(t)

    discriminant = max((a * T)**2 - 4.0 * a * d, 0.0)
    v_pic = (a * T - np.sqrt(discriminant)) / 2.0
    t_acc = v_pic / a

    return np.where(
        t < t_acc,
        0.5 * a * t**2,                                   # accélération
        np.where(
            t <= T - t_acc,
            0.5 * a * t_acc**2 + v_pic * (t - t_acc),     # vitesse constante
            d - 0.5 * a * (T - t)**2,                     # décélération
        ),
    )


def _axe_temps(T, dt):
    """Axe du temps de 0 à T inclus, avec un pas effectif <= dt.

    Le dernier échantillon tombe exactement sur T : la trajectoire finit bien
    sur la pose d'arrivée, et timediagram retrouve les bons instants.
    """
    n_reel = max(1.0, np.ceil(T / dt - 1e-9))
    _verifier_nb_echantillons(n_reel)
    return np.linspace(0.0, T, int(n_reel) + 1)


def _facteur_ralentissement_bras(angles, T, v_max_deg_s, a_max_deg_s2):
    """Facteur k >= 1 par lequel il faut ralentir le mouvement pour respecter les
    limites des moteurs des bras (colonnes 0 à 2 de angles).

    Vitesses et accélérations sont estimées par différences finies sur les
    échantillons. Ralentir le mouvement d'un facteur k (même trajet, durée × k)
    divise les vitesses par k et les accélérations par k², d'où :
        k = max(1, v_mesurée / v_max, sqrt(a_mesurée / a_max))
    Les bords sont ignorés pour l'accélération : la différence finie y est
    d'ordre 1 et donne des valeurs parasites.
    """
    n = len(angles)
    if n < 2:
        return 1.0
    t = np.linspace(0.0, T, n)
    v = np.gradient(angles[:, :3], t, axis=0)
    k_v = np.max(np.abs(v)) / v_max_deg_s
    k_a = 0.0
    if n >= 6:
        a = np.gradient(v, t, axis=0)[2:-2]
        k_a = np.sqrt(np.max(np.abs(a)) / a_max_deg_s2)
    return max(1.0, float(k_v), float(k_a))


def angles_mgi(poses):
    positions = np.atleast_2d(poses)
    angles = DeltaInverse(positions)
    valides = np.isfinite(angles).all(axis=1) & (np.abs(angles) <= 90.0).all(axis=1)
    if not valides.all():
        raise ValueError(f"Pose inatteignable : {positions[~valides][0]}")
    return angles


def texte_angles(angles):
    return " ".join(f"{angle:.4f}" for angle in angles)


def commande_articulaire(depart, arrivee):
    q0, q1 = angles_mgi([depart, arrivee])
    distances = np.abs(q1 - q0)
    duree = float(np.max(_temps_min_trapeze(distances, V_MAX_DEG_S, A_MAX_DEG_S2)))
    if duree == 0.0:
        return None, q1

    temps = _axe_temps(duree, 0.01)
    profils = np.column_stack([
        _profil_trapeze(temps, distance, duree, A_MAX_DEG_S2) for distance in distances
    ])
    _verifier_chemin_articulaire(q0 + np.sign(q1 - q0) * profils)
    return f"J {duree:.4f} {A_MAX_DEG_S2:.3f} {texte_angles(q1[:NB_MOTEURS])}", q1


def commande_ligne(depart, arrivee):
    depart = np.asarray(depart, dtype=float)
    delta = np.asarray(arrivee, dtype=float) - depart
    distance = np.linalg.norm(delta)
    if distance == 0.0:
        return None, angles_mgi(depart)[0]

    vitesse = V_MAX_MM_S / distance
    acceleration = A_MAX_MM_S2 / distance
    facteur = 1.0
    for _ in range(10):
        v = vitesse / facteur
        a = acceleration / facteur**2
        duree = float(_temps_min_trapeze(1.0, v, a))
        temps = _axe_temps(duree, 0.001)
        avancement = _profil_trapeze(temps, 1.0, duree, a)
        angles = angles_mgi(depart + avancement[:, None] * delta)
        ralentissement = _facteur_ralentissement_bras(angles, duree, V_MAX_DEG_S, A_MAX_DEG_S2)
        if ralentissement <= 1.001:
            break
        facteur *= ralentissement
    else:
        raise ValueError("La trajectoire d?passe les limites des bras.")

    fins = np.linspace(0.0, duree, NB_SEGMENTS + 1)[1:]
    points = np.column_stack([
        np.interp(fins, temps, angles[:, moteur]) for moteur in range(NB_MOTEURS)
    ])
    dt_ms = max(1, round(duree * 1000.0 / NB_SEGMENTS))
    return f"L {dt_ms} {texte_angles(points.ravel())}", angles[-1]


def envoyer(liaison, commande, delai):
    liaison.write(f"{commande}\n".encode("ascii"))
    limite = time.monotonic() + delai
    tampon = bytearray()
    while time.monotonic() < limite:
        tampon.extend(liaison.readline())
        if not tampon.endswith(b"\n"):
            continue
        ligne = tampon.decode("utf-8", errors="replace").strip()
        tampon.clear()
        if ligne:
            print(ligne)
        if ligne.startswith("ERREUR"):
            return None
        mots = ligne.split()
        if mots and mots[0] == "OK":
            return [float(valeur) for valeur in mots[1:]]
    raise TimeoutError("Réponse du Teensy absente. Vérifiez la pose avant de reprendre.")


def terminal(liaison):
    print("Commandes : zero [X Y Z], joint X Y Z, lineaire X Y Z, position, off, quitter")
    print(f"Indiquez la pose physique avec zero. Pose par défaut : {POSE_DEPART[:3]} mm.")
    pose = None
    while True:
        mots = input("robot> ").split()
        if not mots:
            continue
        action, *arguments = mots
        action = action.lower()
        if action == "quitter" and not arguments:
            return
        try:
            if action in ("position", "off") and not arguments:
                if action == "off":
                    pose = None
                envoyer(liaison, {"position": "P", "off": "OFF"}[action], TIMEOUT_S)
                continue
            if action not in ("zero", "joint", "lineaire"):
                raise ValueError("Commande inconnue.")
            if action == "zero" and not arguments:
                cible = list(POSE_DEPART)
            else:
                xyz = [float(valeur) for valeur in arguments]
                if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                    raise ValueError("Indiquez trois coordonnées X Y Z en mm.")
                cible = xyz
            if action == "zero":
                angles = angles_mgi(cible)[0, :NB_MOTEURS]
                commande = f"Z {texte_angles(angles)}"
            else:
                if pose is None:
                    raise ValueError("Définissez d’abord la pose physique avec zero.")
                calculer = (commande_articulaire if action == "joint"
                            else commande_ligne)
                commande, cible_articulaire = calculer(pose, cible)
                if commande is None:
                    print("Le robot est déjà à cette position.")
                    continue
            pose = None
            angles = envoyer(liaison, commande, TIMEOUT_S)
            if (angles is not None and len(angles) == NB_MOTEURS
                    and all(map(math.isfinite, angles))):
                if action == "zero":
                    pose = cible
                else:
                    angles_atteints = cible_articulaire.copy()
                    angles_atteints[:NB_MOTEURS] = angles
                    pose_atteinte = DeltaForward(angles_atteints)[0]
                    if all(map(math.isfinite, pose_atteinte)):
                        pose = pose_atteinte
        except (ValueError, RuntimeError) as erreur:
            print(f"Erreur : {erreur}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/serial0", help="Port UART du Raspberry Pi")
    args = parser.parse_args()

    try:
        with serial.Serial(args.port, DEBIT, timeout=0.2, write_timeout=2) as liaison:
            print(f"UART actif sur {args.port} à {DEBIT} bauds.")
            terminal(liaison)
    except (EOFError, KeyboardInterrupt):
        print()
    except (TimeoutError, serial.SerialException) as erreur:
        print(erreur, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
