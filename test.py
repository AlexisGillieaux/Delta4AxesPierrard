import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "Coords"))   # Fonctions_Test, fonctionrasp

import Fonctions_Test
from Fonctions_Test import *
# print(getposition())
# FAT_Répétabilité_Coins()
# start()
# fat_precision_robot()
# FAT_Vitesse_Pince()
# FAT_Vitesse_Robot()
# FAT_Aller_Retour()
FAT_Angle_Pince()
# FAT_Précision_Pince()
# FAT_Soulever_Charge()
# fat_precision_robot()
# fat_linear([0,0,-300,0],[100,100,-300,30],[100,-100,-300,90])
# fat_joint([0,0,-350,0],[20,20,-300,90],[20,-20,-300,160])
# stop()
# attendre_confirmation()
