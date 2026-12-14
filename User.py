import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "Coords"))   # fonctionrasp et ses calculs

import fonctionrasp
from fonctionrasp import *
import Fonctions_Test
from Fonctions_Test import *
#############################################################
#NE PAS MODIFIER LES LIGNES CI-DESSOUS, SINON LE PROGRAMME NE FONCTIONNERA PAS#
#############################################################


# protocole_raspberry_teensy("/dev/serial0", 115200,3)
# protocole_raspberry_teensy()

# fin_communication("/dev/serial0",115200,3)
# fin_communication()

# homing()
# stop()
# set_homing(0,0,-450,0)
# start()

# set_homing(0,0,-400,0)
# homing()
# fermerpince()
# ouvrirpince()
stop()
# start()
# mouvement_point_lineaire([0, 0, -460, 175], vitesse_mm_s=250)

# start()
# A=list(getposition(repere="robot"))
# mouvementJoint(
#      depart=A,arrivee=[100, 200, -450, 0],
#      vitesse_moteurs_deg_s=50,acceleration_moteurs_deg_s2=30,
#      vitesse_axe4_deg_s=30,acceleration_axe4_deg_s2=50)

# creer_repere_utilisateur([-50, -200, -460, 0], [0, 0, -460, 0])
# utiliser_repere("utilisateur")
# repere_actif()
# mouvement_point_lineaire([250, 0, 0, 0], vitesse_mm_s=250)
# utiliser_repere("robot")
# creer_repere_outil([0, 0, -460, 0], [35.36, 35.36, -460, 45],[-50, 50, -460, 50],130)
# utiliser_outil("bride")
# utiliser_repere("robot")
# mouvement_point_lineaire([0, 0, -460, 0], vitesse_mm_s=250)
# mouvement_point_lineaire([0, 0, -460,90 ], vitesse_mm_s=250)
# outil_actif()

# mouvement_point_lineaire([0, 0, -300, 0], vitesse_mm_s=250)
# ouvrirpince()
# fermerpince(pou)
# start()
# utiliser_outil("bride")
# mouvement_point_lineaire([0, 0, -460, 0], vitesse_mm_s=250)
# mouvement_point_lineaire([0, 0, -460, 90], vitesse_mm_s=250)
# mouvementJoint(
#      depart=[0,0,-300,0],arrivee=[100, 200, -450, 0],
#      vitesse_axe4_deg_s=30,acceleration_axe4_deg_s2=50)
# mouvementLineaire(depart=[0, 0, -300, 0],arrivee=[100, 200, -450, 0],
#      vitesse_mm_s=100,acceleration_mm_s2=60,    vitesse_bras_deg_s=60,acceleration_bras_deg_s2=60,vitesse_axe4_deg_s=30,acceleration_axe4_deg_s2=50)

# mouvement_point_joint([0, 0, -300, 0])
# mouvement_point_lineaire([100, 200, -450, 0], vitesse_mm_s=100)

# mouvement_point_joint_x(100)
# mouvement_point_joint_x(-100)
# mouvement_point_joint_y(100)
# mouvement_point_joint_y(-100)
# mouvement_point_lineaire_x(100,100)
# mouvement_point_lineaire_x(-100,100)
# mouvement_point_lineaire_z(30,100)
# mouvement_point_lineaire_y(-100,100)

# ouvrirpince()
# fermerpince()
# ouvrirpince(pourcentage=50)
# fermerpince(pourcentage=30)

# attendre_confirmation()

# set_homing(0,0,-400,0)
# homing()
# utiliser_repere("utilisateur")
# creer_repere_utilisateur([0, 0, -300, 0], [249, 0, -300, 0])
# utiliser_repere("utilisateur")
# mouvement_point_lineaire([249, 0, 0, -40], vitesse_mm_s=100)
# repere_actif()
# A=list(getposition())
# print(A)
# print(A[0])
# set_homing(A[0], A[1], -300, A[3])
# homing()
# utiliser_repere("robot")
# homing()
# mouvement_point_joint_axe4(-100)
# mouvement_point_lineaire_axe4(100)

# envoie_matrice( [[0, 0, -300, 0, 10], [20, 10, -300, 0, 10]])
# ouvrirpince()
# fermerpince()
#mouvement_point_joint([0,0,-350,0])
# start()
# homing()
# ouvrirpince()
# mouvement_point_joint_x(100)
# mouvement_point_joint_x(-100)
# mouvement_point_joint_y(100)
# mouvement_point_joint_y(-100)
# mouvement_point_lineaire_x(100,100)
# mouvement_point_lineaire_x(-100,100)
# mouvement_point_lineaire_z(30,100)
# mouvement_point_lineaire_y(-100,100)
# set_homing(0,0,-450,0)
# mouvement_point_lineaire([249, 0, -460, -40], vitesse_mm_s=100)
# mouvement_point_joint([0, 0, -400, 0])

# stop()
# # ouvrirpince()
# mouvement_point_lineaire_z(-60,100)
# mouvement_point_joint_x(100)
# fermerpince()
# mouvement_point_lineaire_z(60,100)
# ouvrirpince()
# mouvement_point_lineaire([100, 160, -300, -40], vitesse_mm_s=100)
# mouvement_point_joint([0, 0, -300, 0], vitesse_moteurs_deg_s=50)
# homing()
# mouvementJoint(
#     depart=[0, 0, -283, 0],
#     arrivee=[100, 0, -342.5, 0],
#     vitesse_moteurs_deg_s=50,
#     acceleration_moteurs_deg_s2=30,
#     vitesse_axe4_deg_s=30,
#     dt_s=0.1,
#     port="/dev/serial0",
#     acceleration_axe4_deg_s2=50,
    

# )
# stop()
# )
# stop()
# mouvementJoint(
#     depart=[0, 0, -400, 0],
#     arrivee=[100, 200, -450, 0],
#     vitesse_moteurs_deg_s=50,
#     acceleration_moteurs_deg_s2=30,
#     vitesse_axe4_deg_s=30,
#     dt_s=0.1,
#     port="/dev/serial0",
#     acceleration_axe4_deg_s2=50,
    

# )
# mouvementJoint(
#      depart=[0, 0, -510, 0],
#      arrivee=[0,0, -520, 0],
#      vitesse_moteurs_deg_s=50,
#      acceleration_moteurs_deg_s2=30,
#      vitesse_axe4_deg_s=30,
#      dt_s=0.1,
#      port="/dev/serial0",
#      acceleration_axe4_deg_s2=50,
#  )
# mouvementLineaire(
#     depart=[0, -0, -520, 0],
#     arrivee=[249,0, -450, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     arrivee=[249, 0, -450, 0],
#     depart=[249,0, -509, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     arrivee=[0, -0, -520, 0],
#     depart=[249,0, -450, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementJoint(
#     arrivee=[0, 0, -450, 0],
#     depart=[0, 0, -400, 0],
#     vitesse_moteurs_deg_s=50,
#     acceleration_moteurs_deg_s2=30,
#     vitesse_axe4_deg_s=30,
#     dt_s=0.1,
#     port="/dev/serial0",
#     acceleration_axe4_deg_s2=50,
    

# )
# mouvementJoint(
#     depart=[0, -249, -500, 0],
#     arrivee=[0, 249, -500, 0],
#     vitesse_moteurs_deg_s=50,
#     acceleration_moteurs_deg_s2=30,
#     vitesse_axe4_deg_s=30,
#     dt_s=0.1,
#     port="/dev/serial0",
#     acceleration_axe4_deg_s2=50,
    

# )
# mouvementJoint(
#     depart=[0, 249, -500, 0],
#     arrivee=[0, 0, -342.5, 0],
#     vitesse_moteurs_deg_s=50,
#     acceleration_moteurs_deg_s2=30,
#     vitesse_axe4_deg_s=30,
#     dt_s=0.1,
#     port="/dev/serial0",
#     acceleration_axe4_deg_s2=50,
    
# )
# mouvementLineaire(
#     depart=[0, 0, -400, 0],
#     arrivee=[-249,0, -450, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     arrivee=[0, -249, -330, 0],
#     depart=[-249,0, -450, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     depart=[0, -249, -330, 0],
#     arrivee=[0,0, -400, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     arrivee=[0, 0, -342.5, 0],
#     depart=[-200,0, -342.5, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     depart=[-190, -100, -400, 0],
#     arrivee=[190, -180, -500, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     depart=[190, -180, -500, 0],
#     arrivee=[190, 100, -400, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )
# mouvementLineaire(
#     depart=[190, 100, -400, 0],
#     arrivee=[0, 0, -342.5, 0],
#     vitesse_mm_s=150,
#     acceleration_mm_s2=2500,
#     vitesse_bras_deg_s=80,
#     acceleration_bras_deg_s2=1000,
#     vitesse_axe4_deg_s=120,
#     acceleration_axe4_deg_s2=100,
#     dt_s=0.01,
#     port="/dev/serial0",
# )