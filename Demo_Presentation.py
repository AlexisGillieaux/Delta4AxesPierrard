"""Démonstration en boucle pour la présentation.

Lancer depuis le Raspberry : python3 Demo_Presentation.py
Ctrl+C : le robot finit le mouvement en cours, puis stop() le ramène au repos et coupe les moteurs.
         Un 2e Ctrl+C quitte tout de suite (le robot finit quand même son mouvement, puis reste sous couple).

Coordonnées dans le repère robot, pour le centre de la bride : x, y, z en mm, rz en degrés.
Le repère utilisateur et l'outil enregistrés dans le Teensy ne sont ni utilisés ni modifiés.
"""
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "Coords"))   # fonctionrasp et ses calculs

from fonctionrasp import attendre_fin_mouvement, getposition, mouvementJoint, start, stop

# Le robot va de point en point (mouvement joint), attend ATTENTE_S, puis recommence au 1er point.
# Un mouvement joint ne va pas en ligne droite : en passant près du centre, il descend plus bas que
# ses deux extrémités (jusqu'à 45 mm). Si un trajet sort de la zone d'action, le Python le refuse
# avant de bouger.
POINTS = [
    (0, 0, -350, 0),
    (220, 90, -380, 90),
    (-150, -150, -410, -90),
]
ATTENTE_S = 5
VITESSE_DEG_S = 60   # vitesse des bras et de l'axe 4

arret_demande = False


def demander_arret(signum, frame):
    """Ctrl+C : ne coupe pas une communication avec le Teensy en plein milieu."""
    global arret_demande
    arret_demande = True
    signal.signal(signal.SIGINT, signal.default_int_handler)   # un 2e Ctrl+C quitte tout de suite
    print("\nArrêt demandé : fin du mouvement en cours, puis stop().")


def aller_a(point):
    """Mouvement joint jusqu'au point, puis attend que le robot y soit."""
    attendre_fin_mouvement()
    depart = getposition(repere="robot", outil="bride")
    mouvementJoint(
        depart,
        point,
        vitesse_moteurs_deg_s=VITESSE_DEG_S,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=VITESSE_DEG_S,
        acceleration_axe4_deg_s2=80,
        dt_s=0.1,
        repere="robot",
        outil="bride",
    )
    attendre_fin_mouvement()


def attendre(duree_s):
    """Attend duree_s secondes, ou moins si Ctrl+C est pressé."""
    fin = time.monotonic() + duree_s
    while not arret_demande and time.monotonic() < fin:
        time.sleep(0.1)


signal.signal(signal.SIGINT, demander_arret)
start()   # remet les moteurs sous couple, homing, axe 4 à 0

cycle = 0
while not arret_demande:
    cycle += 1
    print(f"Cycle {cycle}")
    for point in POINTS:
        if arret_demande:
            break
        print("  Vers", point)
        aller_a(point)
        attendre(ATTENTE_S)

stop()
print("Robot au repos, moteurs coupés.")
