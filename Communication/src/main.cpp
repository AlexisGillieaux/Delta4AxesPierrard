/*
 * main.cpp : programme du robot delta, sur le Teensy 4.1
 *
 * Le Raspberry Pi (Coords/fonctionrasp.py) calcule les trajectoires et les envoie par
 * Serial1. Le Teensy les vérifie, puis les fait exécuter par les variateurs A6-RS (RS485,
 * bibliothèque A6RS : un seul mode, les segments, pour les mouvements JOINT et LINEAIRE).
 *
 * Liaisons :
 *   Raspberry Pi : Serial1 (RX1 broche 0, TX1 broche 1), 115200 bauds, lignes de texte
 *   Variateurs   : Serial2 (RX2 broche 7, TX2 broche 8), DE/RE broche 2, Modbus RTU 115200
 *   PC (USB)     : journal de tout ce qui se passe (facultatif). Les commandes du Raspberry
 *                  peuvent aussi y être tapées (réponse sur le PC), et "?" donne l'état.
 *
 * Protocole (une seule réponse par échange : le Python ne lit qu'une ligne après chaque envoi)
 *   PING                  -> OK PRET POUR COMMUNICATION
 *                            ERROR ... si le robot ne peut pas bouger, ou si un mouvement lancé
 *                            plus tôt a échoué (dit une seule fois)
 *   TYPE JOINT | TYPE LINEAIRE  (rien) : type du mouvement, avant START_MATRIX
 *   START_MATRIX          (rien)
 *   a1 a2 a3 a4 duree_ms  (rien) : angles moteurs en CENTIÈMES de degré (θ = 0 bras
 *                         horizontal, θ > 0 vers le bas ; a4 = θ4, rotation du plateau, servo
 *                         Dynamixel), duree_ms = pas de temps (le même partout)
 *   END_MATRIX            -> MATRIX_DONE : mouvement lancé, ou mis en file si un autre est en cours
 *                            ERROR_... : refusé, la raison est dans le message
 *                         JOINT : les variateurs ne font que départ -> arrivée (un trapèze par
 *                         moteur). UNE matrice JOINT = UN mouvement : plusieurs mouvements (ex. un
 *                         aller-retour) dans la même matrice sont refusés (ERROR_JOINT_PLUSIEURS_
 *                         MOUVEMENTS) ; envoyer une matrice par mouvement, elles sont enchaînées.
 *                         LINEAIRE : le chemin est suivi (16 segments).
 *   STOP                  -> STOPPED : FIN DE COMMUNICATION seulement (fonctionrasp.py l'envoie
 *                            juste après MATRIX_DONE) : le robot CONTINUE son mouvement
 *   OPEN n | CLOSE n      -> OK OPEN n | OK CLOSE n quand la pince a fini (1,5 s au plus), ERROR ...
 *                            sinon. OPEN n : ouverte à n % (100 = grande ouverte) ; CLOSE n : fermée à
 *                            n % (100 = fermée). La fermeture serre avec une force limitée (mode 5 du
 *                            servo) : elle s'arrête sur la pièce et la tient. Voir RÉGLAGES, PINCE.
 *                            Une pince coupée par SERVO_OFF est d'abord remise sous couple.
 *   SERVO_OFF TOUS | PINCE | AXE4 -> SERVO_OFF_DONE : coupe le couple de la pince et/ou de l'axe 4
 *                            (servos libres : la pince lâche sa pièce). Refusé pendant un mouvement.
 *                            Ils restent coupés jusqu'à SERVO_ON, HOMING, ou OPEN / CLOSE (pince).
 *   SERVO_ON TOUS | PINCE | AXE4  -> SERVO_ON_DONE : les remet sous couple, là où ils sont
 *   HOMING                -> MATRIX_DONE ou ERROR_... : mouvement JOINT vers la pose de homing
 *                            (HOMING_DEG = 0 0 0, bras horizontaux, ou celle de SET_HOMING), axe 4
 *                            à HOMING_AXE4_DEG = 0 (ou au t4 de SET_HOMING). Remet d'abord sous
 *                            couple les bras coupés par STOP_AFTER_MOVE, la pince et l'axe 4. Le
 *                            Teensy fabrique lui-même la liste de points, qui passe par les mêmes
 *                            vérifications qu'une matrice reçue, et attend comme elle son tour
 *                            dans la file si un mouvement est en cours.
 *   SET_HOMING x y z t4   -> HOMING_SET ou ERROR_SET_HOMING : nouvelle pose de homing, en mm dans
 *                            le repère de la base, t4 = θ4 en degrés. Rien ne bouge. Oubliée au
 *                            redémarrage du Teensy (retour à HOMING_DEG et HOMING_AXE4_DEG).
 *   GETPOSITION           -> POSITION x y z t4 : position de la bride à cet instant (mm, repère de
 *                            la base), calculée avec les positions lues dans les variateurs, et θ4
 *                            (degrés) lu dans le servo de rotation. Possible aussi pendant un
 *                            mouvement ou hors couple. ERROR_GETPOSITION si un variateur ne répond pas.
 *   WAIT_MOTION           -> MOTION_DONE, envoyé seulement quand le mouvement en cours et la file
 *                            sont finis (tout de suite si rien ne bouge) ; ERROR ... si un mouvement
 *                            a échoué ou si le robot n'est plus prêt
 *   STOP_AFTER_MOVE       -> STOP_QUEUED, puis COUPE LE COUPLE quand les mouvements sont finis (fin de
 *                            stop() du Raspberry) : bras, pince et axe 4. Refusé (ERROR_...) si le
 *                            plateau devait s'arrêter plus haut que ARRET_Z_MAX_MM. Un mouvement qui
 *                            échoue ou qu'on arrête annule la coupure. Ensuite le robot reste hors
 *                            couple : HOMING (start()
 *                            du Raspberry) ou on (PC) le remet sous couple.
 *   SET_FRAME x y z rz    -> FRAME_SET : garde le repère utilisateur (origine en mm dans le repère
 *                            robot, rz = angle de son axe X en degrés, Z vertical) et le rend actif
 *   USE_FRAME ROBOT | USER -> FRAME_USED : choisit le repère actif ; ERROR_USE_FRAME si le repère
 *                            utilisateur n'a pas été donné
 *   GET_FRAME             -> FRAME ROBOT | FRAME USER, suivi de x y z rz si le repère utilisateur est
 *                            connu. Le Teensy garde le repère pour les programmes du Raspberry, qui
 *                            font eux-mêmes la conversion : matrices, SET_HOMING et GETPOSITION restent
 *                            dans le repère robot. Redémarrage du Teensy : repère robot, rien de gardé.
 *   SET_TOOL x y z        -> TOOL_SET : garde l'outil (pointe en mm dans le repère de la bride, calculée
 *                            par creer_repere_outil(), méthode 3 points) et le rend actif
 *   USE_TOOL BRIDE | OUTIL -> TOOL_USED : choisit ce que suivent les mouvements ; ERROR_USE_TOOL si
 *                            l'outil n'a pas été donné
 *   GET_TOOL              -> TOOL BRIDE | TOOL OUTIL, suivi de x y z si l'outil est connu. Comme pour le
 *                            repère : le Raspberry fait la conversion, matrices et GETPOSITION restent
 *                            ceux de la bride. Redémarrage du Teensy : bride, rien de gardé.
 *   autre ligne          (rien) : ignorée (ex. invite "login:" de la console du Raspberry)
 *
 * Commandes du PC seulement (moniteur série, majuscules ou minuscules) :
 *   homing                comme HOMING ci-dessus
 *   pos                   une ligne : angles des bras, pas des variateurs, position x y z de la bride
 *   live                  la même ligne en continu (toutes les PERIODE_LIVE_MS) ; live encore : arrêt
 *   live 100              en continu, toutes les 100 ms (50 à 5000)
 *   arret                 arrête le mouvement en cours et vide la file : moteurs SOUS COUPLE, bras
 *                         tenus (dit au Raspberry au prochain PING)
 *   regl                  réglages d'asservissement des 3 variateurs côte à côte (lecture seule),
 *                         <-- DIFFERENT si un paramètre n'a pas la même valeur partout
 *   off                   COUPE LE COUPLE des moteurs (les bras retombent) : demande confirmation,
 *                         taper oui dans les 10 s (toute autre ligne annule). Le robot reste
 *                         ensuite hors couple (PING : ERROR) jusqu'à la commande on.
 *   on                    remet les moteurs sous couple, là où sont les bras, et le robot PRET
 *   ? ou Entrée           état du robot
 *
 * Sécurités : le robot ne lâche jamais ses bras.
 *   - Le couple n'est jamais coupé par ce programme, SAUF par la commande off du PC, après
 *     confirmation, et par STOP_AFTER_MOVE, une fois le plateau arrivé en bas. Un arrêt ou une
 *     erreur relâche seulement DI6, les moteurs tiennent leur position. Pince et axe 4 : couple
 *     coupé seulement par SERVO_OFF et STOP_AFTER_MOVE.
 *   - Chaque matrice est vérifiée avant d'être acceptée : angles dans les butées, vitesse,
 *     configuration possible pour le delta (cinématique de DeltaCoord), arrivée dans le
 *     cadre de travail, départ = position du robot (ou fin du mouvement précédent).
 *   - Variateur en défaut, muet ou hors couple : le mouvement est arrêté (les autres moteurs
 *     tiennent), la file est vidée, PING répond ERROR. Dès que tous les variateurs répondent
 *     sans défaut, le robot se remet sous couple, sans bouger, et redevient PRET.
 *   - Raspberry éteint ou débranché : le mouvement en cours et la file continuent, puis le
 *     robot tient sa position. Une matrice coupée en plein envoi est abandonnée après
 *     MATRICE_SILENCE_MS ; les octets parasites et les lignes inconnues sont ignorés.
 *   - Teensy redémarré : les moteurs déjà sous couple ne sont pas coupés (preparerRobot).
 *
 * Réglages au panneau de chaque variateur : voir A6RS.h (C0A.00 à C0A.06, C00.07 = 3, zéro à
 * 5000 bras horizontal, sens : la position augmente quand le bras descend).
 */

#include <Arduino.h>
#include <A6RS.h>
#include <Dynamixel.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* ============================ RÉGLAGES ============================ */

/* Axes 1 à 3 = bras, variateurs A6-RS (bus RS485, bibliothèque A6RS). Le 4e axe (rotation
   du plateau) et la pince sont des servos DYNAMIXEL XC330-M181-T, chacun sur son bus TTL
   (protocole 2.0, 4096 pas par tour) : voir AXE 4 et PINCE plus bas. */
constexpr size_t NB_AXES = 3;
const uint8_t ADRESSES[NB_AXES] = {1, 2, 3};                     // C0A.00 de chaque variateur
const int32_t ZERO_PAS[NB_AXES] = {5000, 5000, 5000};            // position à θ = 0 (bras horizontal)
const int8_t SENS[NB_AXES] = {1, 1, 1};                          // +1 : θ augmente avec la position
const double ANGLE_MIN_DEG[NB_AXES] = {-50.0, -50.0, -50.0};     // butées logicielles (à adapter)
const double ANGLE_MAX_DEG[NB_AXES] = {110.0, 110.0, 110.0};        // bras pendants au repos : 90°
constexpr int32_t TOLERANCE_ARRIVEE_PAS = 25;   // "arrivé" à moins de 25 pas (0,9°) de la cible
constexpr uint32_t DELAI_ARRIVEE_MS = 6000;     // laissé après la durée prévue : avec le réglage actuel
                                                // (C00.06 à 100 %), les derniers pas sont lents
constexpr double VITESSE_MAX_DEG_S = 90.0;      // vitesse max d'un axe dans une matrice (= 15 tr/min)
constexpr uint16_t VITESSE_LIMITE_RPM = 15;     // la même limite, pour la bibliothèque
constexpr uint32_t RAMPE_SEGMENT_MS = 5000;     // rampes entre deux segments d'une ligne. C11.0A est
                                                // le temps pour aller de 0 à 1000 tr/min : 5000 ms
                                                // donnent environ 15 ms à 3 tr/min
constexpr bool ATTENTE_ENTRE_SEGMENTS = false;  // true : segments en mode C11.00 = 0, chaque moteur ATTEND
                                                // l'instant prévu à la fin de chaque segment. Les 3 bras
                                                // restent à l'heure (même un bras qui devrait tourner
                                                // sous 1 tr/min) mais s'arrêtent à chaque segment
                                                // (à-coups). Pour changer : bras au repos, variateurs
                                                // ÉTEINTS puis rallumés (réglage "At stop"), puis Teensy.
                                                // À valider sur le robot.
constexpr uint32_t UNITES_DUREE_MS = 1000;     // trajectoire d'au moins 1 s qui ne bouge aucun bras
constexpr double UNITES_EXCURSION_DEG = 1.0;    // de 1° : angles reçus en degrés au lieu de centièmes
constexpr int32_t TOLERANCE_JOINT_PAS = 3;      // JOINT : un point peut dépasser de 3 pas (0,1°) l'intervalle
                                                // départ-arrivée de son axe (arrondis des angles reçus)
constexpr double ECART_LIGNE_MAX_MM = 15.0;      // ligne ACCEPTÉE quand même, avec un avertissement dans le
                                                // journal du PC, si la bride s'écarte de plus de 15 mm du
                                                // chemin demandé : le variateur n'accepte que des tr/min
                                                // ENTIERS (1 tr/min = 6°/s), chaque moteur est un peu en
                                                // avance ou en retard ; si les 3 le sont de la même façon
                                                // (ex. ligne verticale au centre), la bride reste sur la ligne
constexpr size_t CHEMIN_MAX = 200;              // points du chemin demandé gardés pour ce calcul
constexpr size_t ECHANTILLONS_LIGNE = 1000;     // instants où la bride réelle est calculée

/* HOMING : position de référence des bras au démarrage (SET_HOMING la remplace) et allure du
   mouvement (comme test_joint) */
const double HOMING_DEG[NB_AXES] = {0.0, 0.0, 0.0};   // bras horizontaux : bride à z = -282,8 mm
constexpr double HOMING_VITESSE_DEG_S = 20.0;   // 20°/s = 3,3 tr/min
constexpr double HOMING_ACCEL_DEG_S2 = 40.0;
constexpr double HOMING_DUREE_MIN_S = 0.5;
constexpr int32_t HOMING_PAS_MS = 20;           // un point toutes les 20 ms

/* PINCE : servo DYNAMIXEL XC330 sur Serial7 (RX7 broche 28, TX7 broche 29), sens du bus par la
   broche OE 30 (SN74LVC2G241). Réglages d'usine du servo : ID 1, 57600 bauds. Mode 5 (position avec
   courant limité) : il ferme avec FORCE_PINCE_POURCENT de son courant maximum, s'arrête sur la pièce
   et la serre. Le pourcentage de OPEN / CLOSE suit OuverturePince.cpp : position entre les
   deux angles ci-dessous. */
constexpr uint8_t PINCE_OE = 30;
constexpr uint32_t PINCE_DEBIT = 57600;
constexpr double ANGLE_PINCE_OUVERTE_DEG = 230.0; // mesuré avec test_dynamixel : grande ouverte
constexpr double ANGLE_PINCE_FERMEE_DEG = 180.0;  // fermée SANS pièce (NAN : OPEN/CLOSE refusés)
constexpr double FORCE_PINCE_POURCENT = 70.0;   // force de serrage (100 % : risque de chauffe)
constexpr uint32_t VITESSE_PINCE = 100;         // x 0,229 tr/min = 137°/s
constexpr uint32_t ACCELERATION_PINCE = 50;     // x 214,6 tr/min²
constexpr uint32_t PINCE_IMMOBILE_MS = 200;     // arrêtée avant sa consigne : elle serre la pièce
constexpr uint32_t PINCE_DUREE_MAX_MS = 1500;   // la réponse part avant les 2 s d'attente du Raspberry

/* AXE 4 (rotation du plateau) : servo DYNAMIXEL XC330 sur Serial8 (RX8 broche 34, TX8 broche 35),
   sens du bus par la broche OE 36. Réglages d'usine : ID 1, 57600 bauds. θ4 (4e colonne des
   matrices, en degrés moteur : θ4 = rz tant que RAPPORT_AXE4 = 1 dans delta_transform.py) donne
   la position du servo AXE4_ZERO_PAS + AXE4_SENS * θ4 (4096 pas par tour). Avec le zéro à 150,9°,
   θ4 = -170 tombe sous 0° du servo (-217 pas) : servo en mode 4 (position étendue, plusieurs
   tours, consignes négatives possibles). Sa position n'est sûre qu'à un tour près (remise sur un
   tour quand il est rallumé) : au réglage, le Teensy prend le tour qui met θ4 au plus près de 0.
   Avec des butées au-delà de ±180°, une même lecture peut venir de deux θ4 permis (ex. +179 et
   -181) : au réglage, un plateau dans cette zone ambiguë (|θ4| >= 178° avec ±181°) est laissé
   libre, à ramener à la main (le câble pourrait sinon s'enrouler d'un tour de plus).
   Toute consigne est ramenée entre AXE4_MIN_DEG et AXE4_MAX_DEG. Profil en TEMPS : pendant un
   mouvement, le Teensy lui envoie toutes les AXE4_PERIODE_MS la position prévue AXE4_AVANCE_MS
   plus tard, à atteindre en AXE4_AVANCE_MS. Il tourne donc en même temps que les bras. */
constexpr uint8_t AXE4_OE = 36;
constexpr uint32_t AXE4_DEBIT = 57600;
constexpr int32_t AXE4_ZERO_PAS = 1717;         // position du servo à θ4 = 0 (150,9°), mesurée
constexpr int8_t AXE4_SENS = 1;                 // +1 : θ4 > 0 fait monter la position du servo. À VÉRIFIER
constexpr double AXE4_MIN_DEG = -181.0;         // butées de θ4 : jamais plus de 181° du zéro (câble de la pince)
constexpr double AXE4_MAX_DEG = 181.0;
constexpr double AXE4_DEPASSEMENT_DEG = 1.0;    // au réglage, θ4 plus loin que les butées + 1° : servo libre
constexpr double AXE4_VITESSE_MAX_DEG_S = 180.0;   // vitesse max de θ4 dans une matrice
constexpr double AXE4_ECART_DEPART_DEG = 1.0;   // matrice refusée si θ4 part de plus loin
constexpr double HOMING_AXE4_DEG = 0.0;         // θ4 du homing (SET_HOMING le remplace)
constexpr uint32_t AXE4_PERIODE_MS = 20;
constexpr uint32_t AXE4_AVANCE_MS = 100;        // une pause du Teensy plus courte ne l'arrête pas
constexpr uint8_t AXE4_ECHECS_MAX = 5;          // envois ratés de suite : mouvement arrêté
constexpr size_t AXE4_POINTS = 101;             // points de θ4 gardés par mouvement (en file aussi)
static_assert(AXE4_MAX_DEG + AXE4_DEPASSEMENT_DEG < 360.0 && AXE4_MIN_DEG - AXE4_DEPASSEMENT_DEG > -360.0,
              "butees de l'axe 4 a moins d'un tour du zero : sinon theta4 = 0 lui-meme serait ambigu");

/* STOP_AFTER_MOVE : pas de coupure du couple si le plateau s'arrête plus haut (il tomberait).
   stop() de fonctionrasp.py s'arrête à z = -395 : avec la pince montée, c'est la hauteur de repos */
constexpr double ARRET_Z_MAX_MM = -390.0;

constexpr uint32_t PERIODE_LIVE_MS = 200;       // affichage en continu sur le PC (5 lignes/s)

/* Cadre de travail de la bride (mm, repère de la base), comme trajectoires4Axes.py */
/* Le cadre n'est pas atteignable partout (butées des bras -50° à 110°, géométrie mesurée) :
   carré ±250 mm entier de z = -297 à -310 ; ±200 de -295 à -454 ; ±150 de -288 à -530 ; ±100 de
   -273 à -579 ; disque de 250 mm de rayon (limite de fonctionrasp.py) de -296 à -492. Hors de
   ça, les points sont refusés par les butées (ERROR_ANGLE_HORS_BUTEES). */
const double CADRE_MIN_MM[3] = {-250.0, -250.0, -600.0};
const double CADRE_MAX_MM[3] = {250.0, 250.0, -250.0};

/* Géométrie du robot (mm), mesurée sur le robot le 09/12/2026, la même que dans
   Coords/DeltaCoord_fixed (1).py (le Raspberry calcule les angles avec, le Teensy les vérifie) */
constexpr double W_BASE = 200.0;                // centre du robot -> axe d'un moteur (perpendiculaire)
constexpr double R_PLAT = 50.0;                 // centre du plateau -> axe des 2 rotules du bas d'une paire
constexpr double W_PLAT = R_PLAT / 2;
constexpr double L_BRAS = 200.0;                // axe du moteur -> axe des 2 rotules du haut
constexpr double L_BARRE = 450.0;               // centre à centre des rotules d'une barre

constexpr uint32_t DEBIT_PI = 115200;
constexpr uint32_t DEBIT_VARIATEURS = 115200;
constexpr uint8_t PIN_DE_RE = 2;                // DE et RE du MAX3485
constexpr size_t MAX_POINTS = 9999;             // comme fonctionrasp.py
constexpr size_t TAILLE_LIGNE = 128;
constexpr size_t FILE_MAX = 8;                  // mouvements en attente au plus
constexpr uint32_t MATRICE_SILENCE_MS = 5000;   // matrice abandonnée si plus rien n'arrive
constexpr uint32_t CONTROLE_MOUVEMENT_MS = 200; // contrôle des variateurs pendant un mouvement
constexpr uint32_t CONTROLE_REPOS_MS = 500;     // au repos
constexpr uint32_t REPRISE_MS = 2000;           // essai de remise en marche après un défaut

HardwareSerialIMXRT &raspberry = Serial1;

/* ================================================================== */

static_assert(NB_AXES == 3, "3 bras sur les variateurs A6-RS ; l'axe 4 est un Dynamixel, sur un autre bus");

A6RS bus(Serial2, PIN_DE_RE);
A6RSSuivi suivi;                                // mouvement en cours
bool finAnnoncee = true;

enum class EtatRobot : uint8_t { DEMARRAGE, PRET, DEFAUT };
EtatRobot etat = EtatRobot::DEMARRAGE;
char raison[128] = "demarrage";                 // pourquoi le robot n'est pas PRET
char erreurASignaler[128] = "";                 // échec d'un mouvement, dit au prochain PING
int32_t pasParTour[NB_AXES] = {};               // C00.02 de chaque variateur
uint32_t dernierControleMs = 0;
uint32_t derniereRepriseMs = 0;

/* θ4 d'un mouvement : AXE4_POINTS au plus, régulièrement espacés dans le temps */
struct ProfilAxe4 {
    bool bouge = false;                         // θ4 change pendant le mouvement
    size_t n = 1;
    double pasMs = 0.0;                         // temps entre deux points
    int32_t centiemes[AXE4_POINTS] = {};        // θ4 en centièmes de degré
    double finDeg() const { return centiemes[n - 1] / 100.0; }
};

/* Un mouvement complet : les 3 bras (variateurs) et θ4 (servo) */
struct Mouvement {
    A6RSMouvement bras;
    bool brasBougent = true;                    // false : rotation seule, rien à lancer aux variateurs
    ProfilAxe4 axe4;
};

Mouvement file[FILE_MAX];                       // mouvements reçus pendant un autre
size_t fileDebut = 0;
size_t fileTaille = 0;

enum class Source : uint8_t { RASPBERRY, PC };

/* Matrice en cours de réception, en impulsions : positions[p * NB_AXES + axe] */
DMAMEM int32_t positions[MAX_POINTS * NB_AXES];
DMAMEM int32_t theta4[MAX_POINTS];              // 4e colonne : θ4 en centièmes de degré
struct Reception {
    bool active = false;
    Source source = Source::RASPBERRY;
    bool typeConnu = false;
    TypeMouvement type = TypeMouvement::JOINT;
    size_t nbPoints = 0;
    int32_t pasMs = 0;
    char erreur[128] = "";                      // première erreur ("" : aucune)
    uint32_t derniereLigneMs = 0;
};
Reception rx;
bool typeEnAttente = false;                     // ligne TYPE reçue, START_MATRIX attendu
TypeMouvement typeRecu = TypeMouvement::JOINT;

uint8_t memoireReception[16384];                // Serial1 : 1,4 s de données à 115200 bauds

struct LecteurLigne {
    char texte[TAILLE_LIGNE];
    size_t longueur = 0;
    bool tropLongue = false;
};
LecteurLigne lignePi;
LecteurLigne lignePC;
bool pcConnecte = false;

constexpr uint32_t CONFIRMATION_OFF_MS = 10000; // off : oui à taper dans les 10 s
bool coupleCoupe = false;                       // couple coupé exprès : pas de remise automatique
bool coupeParArret = false;                     // ... par STOP_AFTER_MOVE : HOMING peut le remettre
bool arretDemande = false;                      // STOP_AFTER_MOVE reçu : couper à la fin des mouvements
bool attenteFin = false;                        // WAIT_MOTION reçu : MOTION_DONE à la fin des mouvements
Source attenteFinSource = Source::RASPBERRY;
bool offEnAttente = false;                      // off tapé, oui attendu
uint32_t offDemandeMs = 0;

/* Repère utilisateur, gardé entre deux programmes du Raspberry (SET_FRAME, USE_FRAME, GET_FRAME) */
double repereUtilisateur[4] = {};               // x, y, z de l'origine (mm), rz de l'axe X (degrés)
bool repereConnu = false;                       // SET_FRAME reçu depuis le démarrage
bool repereUtilisateurActif = false;            // false : repère robot

/* Outil, gardé lui aussi entre deux programmes (SET_TOOL, USE_TOOL, GET_TOOL) */
constexpr double OUTIL_MAX_MM = 500.0;          // SET_TOOL refusé au-delà (valeur absurde)
double outil[3] = {};                           // pointe de l'outil dans le repère de la bride (mm)
bool outilConnu = false;                        // SET_TOOL reçu depuis le démarrage
bool outilActif = false;                        // false : les mouvements suivent la bride

double homingDeg[NB_AXES] = {HOMING_DEG[0], HOMING_DEG[1], HOMING_DEG[2]};   // pose visée par HOMING
double homingAxe4Deg = HOMING_AXE4_DEG;

Dynamixel axe4Dxl(Serial8, AXE4_OE);
struct EtatAxe4 {
    bool pret = false;                          // trouvé et réglé (mode 4, profil en temps), sous couple
    char raison[96] = "pas encore cherche";
    int32_t zeroPas = AXE4_ZERO_PAS;            // θ4 = 0 dans le tour lu au réglage (AXE4_ZERO_PAS + k x 4096)
    double consigneDeg = 0.0;                   // dernier θ4 envoyé (ou lu au réglage)
    bool actif = false;                         // rotation en cours, suivie par suivreAxe4()
    ProfilAxe4 profil;                          // θ4 du mouvement en cours (ou du dernier)
    uint32_t debutUs = 0;                       // départ du mouvement (celui des bras)
    uint32_t dernierEnvoiMs = 0;
    bool premierEnvoi = false;
    bool dernierEnvoye = false;                 // la position finale est envoyée : il arrive
    uint8_t echecs = 0;                         // envois ratés de suite
    bool coupe = false;                         // couple coupé exprès (SERVO_OFF, stop()) : pas remis tout seul
};
EtatAxe4 axe4;

Dynamixel pinceDxl(Serial7, PINCE_OE);
struct EtatPince {
    bool prete = false;                         // trouvée et réglée (mode 5, force, vitesse)
    char raison[96] = "pas encore cherchee";
    bool enCours = false;                       // mouvement lancé par OPEN / CLOSE
    bool fermeture = false;
    bool attendReponse = false;                 // OK ou ERROR à envoyer à la fin
    Source source = Source::RASPBERRY;
    char reponse[32] = "";                      // OK OPEN n / OK CLOSE n
    uint32_t cible = 0;                         // pas
    uint32_t debutMs = 0, immobileMs = 0, dernierControleMs = 0;
    int32_t derniere = 0;
    bool coupee = false;                        // couple coupé exprès (SERVO_OFF, stop())
};
EtatPince pince;

bool affichageContinu = false;                  // commande live du PC
uint32_t periodeLiveMs = PERIODE_LIVE_MS;
uint32_t prochainAffichageMs = 0;

/* ------------------------- Journal et réponses ------------------------- */

/* Une ligne dans le moniteur du PC, si elle est ouverte (sinon le Teensy attendrait) */
void journal(const char *format, ...)
{
    if (!Serial) {
        return;
    }
    char texte[256];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(texte, sizeof(texte), format, arguments);
    va_end(arguments);
    Serial.printf("[%9lu ms] %s\n", (unsigned long)millis(), texte);
}

/* Texte en ASCII pur (le Python décode en ASCII) : é -> e, ç -> c, autres -> ? */
void versAscii(const char *texte, char *sortie, size_t taille)
{
    size_t j = 0;
    for (size_t i = 0; texte != nullptr && texte[i] != '\0' && j + 1 < taille; i++) {
        const unsigned char c = (unsigned char)texte[i];
        if (c < 0x80) {
            sortie[j++] = (c >= ' ') ? (char)c : ' ';
            continue;
        }
        char lettre = '?';
        if (c == 0xC3) {
            const unsigned char d = (unsigned char)texte[i + 1];
            if (d >= 0xA0 && d <= 0xA5) lettre = 'a';
            else if (d == 0xA7) lettre = 'c';
            else if (d >= 0xA8 && d <= 0xAB) lettre = 'e';
            else if (d >= 0xAC && d <= 0xAF) lettre = 'i';
            else if (d >= 0xB2 && d <= 0xB6) lettre = 'o';
            else if (d >= 0xB9 && d <= 0xBC) lettre = 'u';
            else if (d >= 0x80 && d <= 0x85) lettre = 'A';
            else if (d == 0x87) lettre = 'C';
            else if (d >= 0x88 && d <= 0x8B) lettre = 'E';
            else if (d >= 0x92 && d <= 0x96) lettre = 'O';
            else if (d >= 0x99 && d <= 0x9C) lettre = 'U';
        }
        while ((((unsigned char)texte[i + 1]) & 0xC0) == 0x80) {
            i++;                                // octets de suite du même caractère
        }
        sortie[j++] = lettre;
    }
    sortie[j] = '\0';
}

const char *nomSource(Source source)
{
    return source == Source::RASPBERRY ? "Pi" : "PC";
}

/* La réponse, à celui qui a parlé, en ASCII */
void repondre(Source source, const char *message)
{
    char texte[192];
    versAscii(message, texte, sizeof(texte));
    if (source == Source::RASPBERRY) {
        raspberry.print(texte);
        raspberry.print('\n');
    }
    journal("Teensy -> %s : %s", nomSource(source), texte);
}

const char *erreurBus()
{
    return bus.derniereErreur() ? bus.derniereErreur() : "erreur des variateurs";
}

const char *nomType(TypeMouvement type)
{
    return type == TypeMouvement::JOINT ? "JOINT" : "LINEAIRE";
}

/* ------------------------- Cinématique ------------------------- */

/* Cinématique directe de DeltaCoord : angles des bras (degrés) -> position de la bride (mm).
   false si les barres ne peuvent pas se fermer sur le plateau (configuration impossible). */
bool directe(const double angle[3], double p[3])
{
    const double s3 = sqrt(3.0);
    const double S_PLAT = R_PLAT * 3.0 / s3;
    const double c1 = cos(angle[0] * DEG_TO_RAD), s1 = sin(angle[0] * DEG_TO_RAD);
    const double c2 = cos(angle[1] * DEG_TO_RAD), s2 = sin(angle[1] * DEG_TO_RAD);
    const double c3 = cos(angle[2] * DEG_TO_RAD), s3a = sin(angle[2] * DEG_TO_RAD);
    const double A1[3] = {0.0, -W_BASE - L_BRAS * c1 + R_PLAT, -L_BRAS * s1};
    const double A2[3] = {(s3 / 2) * (W_BASE + L_BRAS * c2) - S_PLAT / 2, 0.5 * (W_BASE + L_BRAS * c2) - W_PLAT,
                          -L_BRAS * s2};
    const double A3[3] = {-(s3 / 2) * (W_BASE + L_BRAS * c3) + S_PLAT / 2, 0.5 * (W_BASE + L_BRAS * c3) - W_PLAT,
                          -L_BRAS * s3a};
    double v12[3], v13[3], ex[3], ey[3], ez[3];
    for (int k = 0; k < 3; k++) {
        v12[k] = A2[k] - A1[k];
        v13[k] = A3[k] - A1[k];
    }
    const double d = sqrt(v12[0] * v12[0] + v12[1] * v12[1] + v12[2] * v12[2]);
    if (d < 1e-9) {
        return false;
    }
    for (int k = 0; k < 3; k++) {
        ex[k] = v12[k] / d;
    }
    const double i = ex[0] * v13[0] + ex[1] * v13[1] + ex[2] * v13[2];
    for (int k = 0; k < 3; k++) {
        ey[k] = v13[k] - i * ex[k];
    }
    const double j = sqrt(ey[0] * ey[0] + ey[1] * ey[1] + ey[2] * ey[2]);
    if (j < 1e-9) {
        return false;
    }
    for (int k = 0; k < 3; k++) {
        ey[k] /= j;
    }
    ez[0] = ex[1] * ey[2] - ex[2] * ey[1];
    ez[1] = ex[2] * ey[0] - ex[0] * ey[2];
    ez[2] = ex[0] * ey[1] - ex[1] * ey[0];
    const double xl = d / 2.0;
    const double yl = (i * i + j * j - 2.0 * i * xl) / (2.0 * j);
    const double zl2 = L_BARRE * L_BARRE - xl * xl - yl * yl;
    if (zl2 < 0.0) {
        return false;
    }
    const double zl = sqrt(zl2);
    /* Deux solutions symétriques par rapport au plan des centres : le plateau est celle du dessous */
    const double zPlus = A1[2] + xl * ex[2] + yl * ey[2] + zl * ez[2];
    const double zMoins = A1[2] + xl * ex[2] + yl * ey[2] - zl * ez[2];
    const double signe = (zPlus < zMoins) ? 1.0 : -1.0;
    for (int k = 0; k < 3; k++) {
        p[k] = A1[k] + xl * ex[k] + yl * ey[k] + signe * zl * ez[k];
    }
    return true;
}

/* Cinématique inverse de DeltaCoord (solve_one_arm) : position de la bride (mm) -> angles des
   bras (degrés). false si le point est hors de portée, ou pas sous la base (z >= 0). */
bool inverse(const double p[3], double angle[3])
{
    const double ROTATION_DEG[3] = {0.0, -120.0, 120.0};   // ramène chaque bras sur l'axe y
    const double a = W_BASE - R_PLAT;
    if (!(p[2] < 0.0)) {
        return false;
    }
    for (int b = 0; b < 3; b++) {
        const double c = cos(ROTATION_DEG[b] * DEG_TO_RAD), s = sin(ROTATION_DEG[b] * DEG_TO_RAD);
        const double x = p[0] * c - p[1] * s;
        const double y = p[0] * s + p[1] * c;
        const double E = 2.0 * L_BRAS * (y + a);
        const double F = 2.0 * L_BRAS * p[2];   // < 0 : le dénominateur plus bas est toujours > 0
        const double G = x * x + y * y + p[2] * p[2] + a * a + L_BRAS * L_BRAS + 2.0 * a * y - L_BARRE * L_BARRE;
        const double discriminant = E * E + F * F - G * G;
        if (!(discriminant >= 0.0)) {
            return false;
        }
        angle[b] = 2.0 * atan((G + E) / (sqrt(discriminant) - F)) * RAD_TO_DEG;
    }
    return true;
}

bool dansCadre(const double p[3])
{
    for (int k = 0; k < 3; k++) {
        if (p[k] < CADRE_MIN_MM[k] - 1e-6 || p[k] > CADRE_MAX_MM[k] + 1e-6) {
            return false;
        }
    }
    return true;
}

/* Position du repère robot vers le repère utilisateur (mm) */
void versRepereUtilisateur(const double p[3], double u[3])
{
    const double c = cos(repereUtilisateur[3] * DEG_TO_RAD), s = sin(repereUtilisateur[3] * DEG_TO_RAD);
    const double dx = p[0] - repereUtilisateur[0], dy = p[1] - repereUtilisateur[1];
    u[0] = c * dx + s * dy;
    u[1] = -s * dx + c * dy;
    u[2] = p[2] - repereUtilisateur[2];
}

/* Pointe de l'outil (repère robot, mm) pour la bride en b, plateau tourné de rz degrés
   (rz = θ4 tant que RAPPORT_AXE4 = 1 dans delta_transform.py). b et pointe peuvent être le même tableau. */
void pointeOutil(const double b[3], double rzDeg, double pointe[3])
{
    const double c = cos(rzDeg * DEG_TO_RAD), s = sin(rzDeg * DEG_TO_RAD);
    const double x = b[0] + c * outil[0] - s * outil[1], y = b[1] + s * outil[0] + c * outil[1];
    pointe[0] = x;
    pointe[1] = y;
    pointe[2] = b[2] + outil[2];
}

double angleDe(size_t axe, int32_t pas)
{
    return A6RSPlanif::angleDepuisImpulsions(pas, ZERO_PAS[axe], SENS[axe], pasParTour[axe]);
}

/* ------------------------- Axe 4 (servo de rotation) ------------------------- */

/* Position du servo (pas, 4096 par tour, signée en mode 4) <-> θ4 (degrés) */
double degAxe4(uint32_t pas)
{
    return AXE4_SENS * ((int32_t)pas - axe4.zeroPas) * 360.0 / 4096.0;
}

uint32_t pasAxe4(double deg)
{
    return (uint32_t)(axe4.zeroPas + AXE4_SENS * (int32_t)lround(deg * 4096.0 / 360.0));
}

/* Tour du servo qui met θ4 au plus près de referenceDeg pour cette position (sa position n'est
   sûre qu'à un tour près : remise sur un tour quand il est rallumé). Référence 0 : θ4 entre -180
   et +180. */
void calerTourAxe4(uint32_t position, double referenceDeg = 0.0)
{
    const double attendu = AXE4_ZERO_PAS + AXE4_SENS * referenceDeg * 4096.0 / 360.0;
    axe4.zeroPas = AXE4_ZERO_PAS + 4096 * (int32_t)floor(((int32_t)position - attendu + 2048) / 4096.0);
}

/* θ4 lu au réglage (référence 0) : true si un autre tour du servo donnerait aussi un θ4 permis
   (butées + AXE4_DEPASSEMENT_DEG). Impossible avec des butées à moins de 180° du zéro. */
bool axe4Ambigu(double deg)
{
    return deg >= 0.0 ? deg - 360.0 >= AXE4_MIN_DEG - AXE4_DEPASSEMENT_DEG
                      : deg + 360.0 <= AXE4_MAX_DEG + AXE4_DEPASSEMENT_DEG;
}

/* Trouve le servo et le règle : mode 4, profil en temps, puis couple (en tenant sa position).
   Mode et profil ne se changent que couple coupé : s'il le faut, le couple est coupé un instant
   (axe vertical, sans poids à tenir : rien ne tombe). Plateau plus loin que les butées : servo
   laissé libre, à ramener à la main (son tour serait ambigu, le câble pourrait s'enrouler). */
bool preparerAxe4()
{
    uint16_t modele;
    uint32_t mode, pilotage, couple, position;
    if (!axe4Dxl.ping(modele) || !axe4Dxl.lire(DXL::MODE, 1, mode) || !axe4Dxl.lire(DXL::PILOTAGE, 1, pilotage)
        || !axe4Dxl.lire(DXL::COUPLE, 1, couple)) {
        snprintf(axe4.raison, sizeof(axe4.raison), "%s", axe4Dxl.erreur());
        return axe4.pret = false;
    }
    if ((mode != 4 || !(pilotage & 4)) && couple) {
        if (!axe4Dxl.ecrire(DXL::COUPLE, 1, 0)) {
            snprintf(axe4.raison, sizeof(axe4.raison), "%s", axe4Dxl.erreur());
            return axe4.pret = false;
        }
        couple = 0;
        journal("Axe 4 : couple coupe un instant pour le regler (mode %lu -> 4, profil en temps)", (unsigned long)mode);
    }
    if ((mode != 4 && !axe4Dxl.ecrire(DXL::MODE, 1, 4))
        || (!(pilotage & 4) && !axe4Dxl.ecrire(DXL::PILOTAGE, 1, pilotage | 4))
        || !axe4Dxl.ecrire(DXL::ACCELERATION, 4, 0)          // profil en temps : vitesse constante
        || !axe4Dxl.ecrire(DXL::VITESSE, 4, AXE4_AVANCE_MS)  // profil en temps : durée (ms)
        || !axe4Dxl.lire(DXL::POSITION, 4, position)) {
        snprintf(axe4.raison, sizeof(axe4.raison), "%s", axe4Dxl.erreur());
        return axe4.pret = false;
    }
    calerTourAxe4(position);
    const double deg = degAxe4(position);
    const bool ambigu = axe4Ambigu(deg);
    if (ambigu || deg < AXE4_MIN_DEG - AXE4_DEPASSEMENT_DEG || deg > AXE4_MAX_DEG + AXE4_DEPASSEMENT_DEG) {
        if (couple) {
            axe4Dxl.ecrire(DXL::COUPLE, 1, 0);
        }
        axe4.consigneDeg = deg;                 // GETPOSITION le donne : le Raspberry ne part pas de là
        snprintf(axe4.raison, sizeof(axe4.raison), "theta4 = %.0f deg, %s : ramener a la main vers 0 (cable detendu)", deg,
                 ambigu ? "tour ambigu" : "hors des butees");
        journal("Axe 4 : %s (servo libre)", axe4.raison);
        return axe4.pret = false;
    }
    if (!couple && !(axe4Dxl.ecrire(DXL::CONSIGNE, 4, position) && axe4Dxl.ecrire(DXL::COUPLE, 1, 1))) {
        snprintf(axe4.raison, sizeof(axe4.raison), "%s", axe4Dxl.erreur());
        return axe4.pret = false;
    }
    axe4.raison[0] = '\0';
    axe4.consigneDeg = deg;
    journal("Axe 4 pret : ID %u, modele %u, theta4 = %.2f deg (servo a %ld pas, zero a %ld)", axe4Dxl.id, modele, deg,
            (long)(int32_t)position, (long)axe4.zeroPas);
    if (deg < AXE4_MIN_DEG || deg > AXE4_MAX_DEG) {
        journal("   ATTENTION : theta4 hors des butees [%.0f, %.0f] : HOMING le ramene", AXE4_MIN_DEG, AXE4_MAX_DEG);
    }
    return axe4.pret = true;
}

/* Prêt à tourner : sous couple. Couple coupé (servo rallumé : sa position est revenue sur un
   tour) ou servo pas prêt : nouveau réglage, qui relit son tour. Couple coupé exprès (SERVO_OFF,
   stop()) : pas prêt, jusqu'à SERVO_ON ou HOMING. */
bool axe4Pret()
{
    if (axe4.coupe) {
        return false;
    }
    uint32_t couple = 0;
    if (axe4.pret) {
        const bool lu = axe4Dxl.lire(DXL::COUPLE, 1, couple);
        if (lu && couple == 1) {
            return true;
        }
        if (lu) {
            journal("Axe 4 : couple coupe (servo rallume ?) : nouveau reglage");
        }
    }
    return preparerAxe4();
}

/* θ4 à cet instant, lu dans le servo */
bool lireAxe4(double &deg)
{
    uint32_t position;
    if (!axe4.pret || !axe4Dxl.lire(DXL::POSITION, 4, position)) {
        return false;
    }
    deg = degAxe4(position);
    return true;
}

/* θ4 du profil à l'instant t (ms depuis le départ), en ligne droite entre deux points */
double angleAxe4A(const ProfilAxe4 &p, double t)
{
    if (p.n < 2 || t <= 0.0) {
        return p.centiemes[0] / 100.0;
    }
    const double x = t / p.pasMs;
    const size_t k = (size_t)x;
    if (k >= p.n - 1) {
        return p.finDeg();
    }
    return (p.centiemes[k] + (x - k) * (p.centiemes[k + 1] - p.centiemes[k])) / 100.0;
}

/* Une consigne au servo, toujours dans les butées ; false si elle n'est pas passée ou si le servo
   signale une erreur */
bool envoyerAxe4(double deg)
{
    deg = constrain(deg, AXE4_MIN_DEG, AXE4_MAX_DEG);
    if (!axe4Dxl.ecrire(DXL::CONSIGNE, 4, pasAxe4(deg))) {
        return false;
    }
    axe4.consigneDeg = deg;
    return !axe4Dxl.alerte();
}

/* Départ de θ4 avec un mouvement (debutUs : départ des bras) */
void demarrerAxe4(const ProfilAxe4 &profil, uint32_t debutUs)
{
    axe4.profil = profil;
    axe4.actif = profil.bouge && axe4.pret;
    axe4.debutUs = debutUs;
    axe4.premierEnvoi = true;
    axe4.dernierEnvoye = false;
    axe4.echecs = 0;
}

/* Arrêt de la rotation là où elle en est (arret, défaut, erreur), servo sous couple */
void arreterAxe4()
{
    if (!axe4.actif) {
        return;
    }
    axe4.actif = false;
    double deg;
    if (lireAxe4(deg) && envoyerAxe4(deg)) {
        journal("   Axe 4 arrete a %.2f deg", deg);
    }
}

/* ------------------------- État du robot ------------------------- */

bool brasEnMouvement()
{
    return suivi.etat == EtatMouvement::EN_COURS || suivi.etat == EtatMouvement::FINITION;
}

/* Bras ou rotation en cours */
bool enMouvement()
{
    return brasEnMouvement() || axe4.actif;
}

void viderFile()
{
    fileDebut = 0;
    fileTaille = 0;
}

/* STOP_AFTER_MOVE en attente, mais le mouvement n'est pas allé au bout : le plateau n'est pas
   là où il devait être, les moteurs continuent de le tenir */
void annulerArret()
{
    if (arretDemande) {
        arretDemande = false;
        journal("STOP_AFTER_MOVE annule : le mouvement n'est pas alle au bout, moteurs NON coupes");
    }
}

/* Échec d'un mouvement : dit au Raspberry au prochain PING (il ne lit rien entre deux envois) */
void signalerErreur(const char *message)
{
    annulerArret();
    versAscii(message, erreurASignaler, sizeof(erreurASignaler));
    journal("ERREUR : %s (sera dite au prochain PING)", erreurASignaler);
}

/* Défaut : mouvement arrêté (DI6 relâchée), file vidée, moteurs JAMAIS coupés */
void passerEnDefaut(const char *message)
{
    annulerArret();
    if (brasEnMouvement()) {
        bus.arreterMouvement(suivi);
    }
    arreterAxe4();
    viderFile();
    versAscii(message, raison, sizeof(raison));
    if (etat != EtatRobot::DEFAUT) {
        journal("DEFAUT : %s. Mouvements arretes, moteurs NON coupes.", raison);
    }
    etat = EtatRobot::DEFAUT;
    derniereRepriseMs = millis();
}

/* true si tous les variateurs répondent et sont sous couple ; sinon la raison */
bool controlerVariateurs(char *message, size_t taille)
{
    for (size_t a = 0; a < NB_AXES; a++) {
        uint16_t e = 0;
        if (!bus.lireEtat(ADRESSES[a], e)) {
            snprintf(message, taille, "variateur %u ne repond pas (cable RS485, alimentation ?)", ADRESSES[a]);
            return false;
        }
        if (e == 3) {
            snprintf(message, taille, "variateur %u en defaut (voir son afficheur)", ADRESSES[a]);
            return false;
        }
        if (e != 2) {
            snprintf(message, taille, "variateur %u hors couple", ADRESSES[a]);
            return false;
        }
    }
    return true;
}

/* Remise en marche : tous les variateurs répondent, aucun en défaut -> mise sous couple sur
   place (preparerRobot ne coupe jamais un moteur déjà sous couple) */
void essayerReprise()
{
    for (size_t a = 0; a < NB_AXES; a++) {
        uint16_t e = 0;
        if (!bus.lireEtat(ADRESSES[a], e)) {
            snprintf(raison, sizeof(raison), "variateur %u ne repond pas (cable RS485, alimentation ?)", ADRESSES[a]);
            return;
        }
        if (e == 3) {
            snprintf(raison, sizeof(raison), "variateur %u en defaut : effacer le defaut au panneau", ADRESSES[a]);
            return;
        }
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        if (pasParTour[a] <= 0 && !bus.lireImpulsionsParTour(ADRESSES[a], pasParTour[a])) {
            pasParTour[a] = 0;
            versAscii(erreurBus(), raison, sizeof(raison));
            return;
        }
    }
    if (!bus.preparerRobot(ADRESSES, NB_AXES, RAMPE_SEGMENT_MS)) {
        versAscii(erreurBus(), raison, sizeof(raison));
        journal("Remise en marche impossible : %s", raison);
        return;
    }
    etat = EtatRobot::PRET;
    raison[0] = '\0';
    dernierControleMs = millis();
    journal("PRET : %u moteurs sous couple, ils tiennent leurs bras", (unsigned)NB_AXES);
}

/* ------------------------- File d'attente ------------------------- */

bool ajouterAFile(const Mouvement &m)
{
    if (fileTaille >= FILE_MAX) {
        return false;
    }
    file[(fileDebut + fileTaille) % FILE_MAX] = m;
    fileTaille++;
    return true;
}

/* Lance les bras (s'ils bougent) puis θ4, au même départ. false : rien n'est lancé (erreurBus()) */
bool lancer(const Mouvement &m)
{
    if (m.brasBougent) {
        if (!bus.lancerMouvement(ADRESSES, NB_AXES, m.bras, suivi)) {
            return false;
        }
        finAnnoncee = false;
    } else {
        suivi = A6RSSuivi();                    // rotation seule : rien à faire faire aux variateurs
        suivi.n = NB_AXES;
        memcpy(suivi.cibles, m.bras.cibles, NB_AXES * sizeof(int32_t));
        suivi.debutUs = suivi.departUs[0] = micros();
    }
    /* Départ réel du premier moteur : pour une ligne, l'écriture des 16 segments dans les
       variateurs prend du temps entre suivi.debutUs et ce départ */
    demarrerAxe4(m.axe4, suivi.departUs[0]);
    return true;
}

void lancerSuivant()
{
    const Mouvement &m = file[fileDebut];
    fileDebut = (fileDebut + 1) % FILE_MAX;
    fileTaille--;
    if (!lancer(m)) {
        char message[160];
        snprintf(message, sizeof(message), "mouvement en file pas lance : %s", erreurBus());
        signalerErreur(message);
        viderFile();
        dernierControleMs = 0;                  // contrôle des variateurs tout de suite
        return;
    }
    journal("Depart du mouvement %s en file (%.0f ms), %u encore en attente", nomType(m.bras.type), m.bras.dureeMs,
            (unsigned)fileTaille);
}

/* Position de départ attendue pour une nouvelle matrice : fin du dernier mouvement en file,
   sinon fin du mouvement en cours, sinon position actuelle */
bool departAttendu(int32_t depart[])
{
    if (fileTaille > 0) {
        const Mouvement &dernier = file[(fileDebut + fileTaille - 1) % FILE_MAX];
        memcpy(depart, dernier.bras.cibles, NB_AXES * sizeof(int32_t));
        return true;
    }
    if (enMouvement()) {
        memcpy(depart, suivi.cibles, NB_AXES * sizeof(int32_t));
        return true;
    }
    return bus.lirePositions(ADRESSES, NB_AXES, depart);
}

/* La même chose pour θ4 (degrés). false si le servo ne répond pas. */
bool departAttenduAxe4(double &deg)
{
    if (fileTaille > 0) {
        deg = file[(fileDebut + fileTaille - 1) % FILE_MAX].axe4.finDeg();
        return true;
    }
    if (enMouvement()) {
        deg = axe4.profil.finDeg();
        return true;
    }
    return lireAxe4(deg);
}

/* Rotation impossible en plein mouvement (servo muet, en erreur) : tout s'arrête, les bras sont
   tenus, l'erreur est dite au Raspberry */
void echecAxe4(const char *cause)
{
    axe4.actif = false;
    axe4.pret = false;                          // nouvel essai de réglage au prochain mouvement qui tourne
    snprintf(axe4.raison, sizeof(axe4.raison), "%s", cause);
    if (brasEnMouvement()) {
        bus.arreterMouvement(suivi);
    }
    viderFile();
    finAnnoncee = true;
    char message[160];
    snprintf(message, sizeof(message), "axe 4 (rotation) : %s. Mouvement arrete, bras tenus", cause);
    signalerErreur(message);
    dernierControleMs = 0;                      // contrôle des variateurs tout de suite
}

/* Pendant un mouvement : θ4 prévu AXE4_AVANCE_MS plus tard, toutes les AXE4_PERIODE_MS. Le servo
   l'atteint en AXE4_AVANCE_MS (profil en temps), à vitesse constante : il suit les points reçus.
   La position finale envoyée, il y arrive en AXE4_AVANCE_MS : la rotation est finie. */
void suivreAxe4()
{
    if (!axe4.actif) {
        return;
    }
    if (axe4.dernierEnvoye) {
        if (millis() - axe4.dernierEnvoiMs >= AXE4_AVANCE_MS) {
            axe4.actif = false;
            journal("   Axe 4 arrive : theta4 = %.2f deg", axe4.consigneDeg);
        }
        return;
    }
    if (!axe4.premierEnvoi && millis() - axe4.dernierEnvoiMs < AXE4_PERIODE_MS) {
        return;
    }
    const double t = (micros() - axe4.debutUs) / 1000.0 + AXE4_AVANCE_MS;
    if (!envoyerAxe4(angleAxe4A(axe4.profil, t))) {
        uint32_t erreurMateriel = 0;
        if (axe4Dxl.alerte() && axe4Dxl.lire(DXL::ERREUR_MATERIEL, 1, erreurMateriel)) {
            char cause[96];
            snprintf(cause, sizeof(cause), "servo en erreur materielle %lu (32 surcharge, 4 chaleur)",
                     (unsigned long)erreurMateriel);
            echecAxe4(cause);
        } else if (++axe4.echecs >= AXE4_ECHECS_MAX) {
            echecAxe4(axe4Dxl.erreur());
        }
        return;                                 // nouvel essai à la prochaine boucle
    }
    axe4.echecs = 0;
    axe4.premierEnvoi = false;
    axe4.dernierEnvoiMs = millis();
    axe4.dernierEnvoye = t >= (axe4.profil.n - 1) * axe4.profil.pasMs;
}

/* ------------------------- Matrices ------------------------- */

/* Lit "a1 a2 a3 a4 duree_ms" : 5 entiers sur 32 bits, durée > 0 */
bool lirePoint(const char *texte, int32_t v[5])
{
    const char *curseur = texte;
    for (int k = 0; k < 5; k++) {
        char *fin;
        errno = 0;
        const long valeur = strtol(curseur, &fin, 10);
        if (fin == curseur || errno == ERANGE || (*fin != '\0' && *fin != ' ' && *fin != '\t')) {
            return false;
        }
        v[k] = (int32_t)valeur;
        curseur = fin;
    }
    while (*curseur == ' ' || *curseur == '\t') {
        curseur++;
    }
    return *curseur == '\0' && v[4] > 0;
}

void commencerMatrice(Source source)
{
    rx = Reception();
    rx.active = true;
    rx.source = source;
    rx.typeConnu = typeEnAttente;
    rx.type = typeRecu;
    rx.derniereLigneMs = millis();
    typeEnAttente = false;
    if (etat != EtatRobot::PRET) {
        snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_ROBOT_PAS_PRET : %.100s", raison);
    }
    journal("%s -> Teensy : START_MATRIX (%s)", nomSource(source), rx.typeConnu ? nomType(rx.type) : "type manquant");
}

void ajouterPoint(const char *texte)
{
    const size_t numero = rx.nbPoints + 1;
    if (rx.erreur[0] != '\0') {
        rx.nbPoints++;                          // déjà une erreur : on compte seulement
        return;
    }
    int32_t v[5];
    if (rx.nbPoints >= MAX_POINTS) {
        snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_MATRIX_FULL (plus de %u points)", (unsigned)MAX_POINTS);
        return;
    }
    if (!lirePoint(texte, v)) {
        snprintf(rx.erreur, sizeof(rx.erreur),
                 "ERROR_EXPECTED_4_ANGLES_AND_POSITIVE_DURATION_MS (point %u : %.30s)", (unsigned)numero, texte);
        return;
    }
    if (rx.nbPoints == 0) {
        rx.pasMs = v[4];
    } else if (v[4] != rx.pasMs) {
        snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_DUREES_DIFFERENTES (point %u : %ld ms au lieu de %ld)",
                 (unsigned)numero, (long)v[4], (long)rx.pasMs);
        return;
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        const double angle = v[a] / 100.0;      // centièmes de degré
        if (angle < ANGLE_MIN_DEG[a] || angle > ANGLE_MAX_DEG[a]) {
            snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_ANGLE_HORS_BUTEES (point %u, axe %u : %.2f deg, [%.0f, %.0f])",
                     (unsigned)numero, (unsigned)(a + 1), angle, ANGLE_MIN_DEG[a], ANGLE_MAX_DEG[a]);
            return;
        }
        positions[rx.nbPoints * NB_AXES + a] =
            A6RSPlanif::impulsionsDepuisAngle(angle, ZERO_PAS[a], SENS[a], pasParTour[a]);
    }
    const double angle4 = v[3] / 100.0;
    if (angle4 < AXE4_MIN_DEG || angle4 > AXE4_MAX_DEG) {
        snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_ANGLE_HORS_BUTEES (point %u, axe 4 : %.2f deg, [%.0f, %.0f])",
                 (unsigned)numero, angle4, AXE4_MIN_DEG, AXE4_MAX_DEG);
        return;
    }
    theta4[rx.nbPoints] = v[3];
    rx.nbPoints++;
}

/* Vérifie toute la trajectoire reçue ; false avec la raison (ERROR_...) dans message */
bool verifierTrajectoire(char *message, size_t taille)
{
    bool departDansCadre = true;
    for (size_t k = 0; k < rx.nbPoints; k++) {
        double angle[3], p[3];
        for (int b = 0; b < 3; b++) {
            angle[b] = angleDe(b, positions[k * NB_AXES + b]);
        }
        if (!directe(angle, p)) {
            snprintf(message, taille, "ERROR_CONFIGURATION_IMPOSSIBLE (point %u : %.2f %.2f %.2f deg)",
                     (unsigned)(k + 1), angle[0], angle[1], angle[2]);
            return false;
        }
        /* Tout le chemin dans le cadre ; s'il part de dehors (robot au repos sous le cadre),
           seule l'arrivée doit y être */
        const bool dedans = dansCadre(p);
        if (k == 0) {
            departDansCadre = dedans;
        }
        if (!dedans && (departDansCadre || k == rx.nbPoints - 1)) {
            snprintf(message, taille, "ERROR_HORS_CADRE (point %u : x %.0f y %.0f z %.0f mm)", (unsigned)(k + 1),
                     p[0], p[1], p[2]);
            return false;
        }
        if (k > 0) {
            for (size_t a = 0; a < NB_AXES; a++) {
                const double ecart = fabs((double)positions[k * NB_AXES + a] - positions[(k - 1) * NB_AXES + a]);
                const double vitesse = ecart * 360.0 / pasParTour[a] * 1000.0 / rx.pasMs;   // °/s
                if (vitesse > VITESSE_MAX_DEG_S) {
                    snprintf(message, taille, "ERROR_VITESSE (point %u, axe %u : %.0f deg/s > %.0f)",
                             (unsigned)(k + 1), (unsigned)(a + 1), vitesse, VITESSE_MAX_DEG_S);
                    return false;
                }
            }
            const double vitesse4 = fabs((double)theta4[k] - theta4[k - 1]) / 100.0 * 1000.0 / rx.pasMs;   // °/s
            if (vitesse4 > AXE4_VITESSE_MAX_DEG_S) {
                snprintf(message, taille, "ERROR_VITESSE (point %u, axe 4 : %.0f deg/s > %.0f)", (unsigned)(k + 1),
                         vitesse4, AXE4_VITESSE_MAX_DEG_S);
                return false;
            }
        }
    }
    return true;
}

/* θ4 change-t-il pendant la trajectoire reçue ? */
bool axe4Bouge()
{
    for (size_t k = 1; k < rx.nbPoints; k++) {
        if (theta4[k] != theta4[0]) {
            return true;
        }
    }
    return false;
}

/* θ4 reçu, ramené à AXE4_POINTS au plus, régulièrement espacés (ligne droite entre deux points
   reçus) : quelques centaines d'octets par mouvement, même en file */
void preparerProfilAxe4(ProfilAxe4 &p)
{
    const double dureeMs = (rx.nbPoints - 1) * (double)rx.pasMs;
    p.bouge = axe4Bouge();
    p.n = min(rx.nbPoints, AXE4_POINTS);
    p.pasMs = (p.n > 1) ? dureeMs / (p.n - 1) : 0.0;
    for (size_t i = 0; i < p.n; i++) {
        const double x = (p.n > 1) ? i * (double)(rx.nbPoints - 1) / (p.n - 1) : 0.0;   // indice reçu
        const size_t k = min((size_t)x, rx.nbPoints - 1);
        const double f = x - k;
        p.centiemes[i] = (k + 1 < rx.nbPoints) ? (int32_t)lround(theta4[k] + f * (theta4[k + 1] - theta4[k])) : theta4[k];
    }
}

/* JOINT : chaque variateur fait UN trapèze, du premier au dernier point ; les points du milieu
   ne sont pas suivis. Ils doivent donc rester, sur chaque axe, entre le départ et l'arrivée.
   Sinon la matrice contient plusieurs mouvements (ex. un aller-retour) : le robot irait
   directement du départ à l'arrivée, autre chose que le chemin reçu et vérifié. */
bool verifierJoint(char *message, size_t taille)
{
    const size_t dernier = rx.nbPoints - 1;
    int32_t pire = 0;                           // plus grand dépassement (pas)
    size_t pireAxe = 0, pirePoint = 0;
    for (size_t a = 0; a < NB_AXES; a++) {
        const int32_t debut = positions[a];
        const int32_t fin = positions[dernier * NB_AXES + a];
        for (size_t k = 1; k < dernier; k++) {
            const int32_t p = positions[k * NB_AXES + a];
            const int32_t depassement = max(min(debut, fin) - p, p - max(debut, fin));
            if (depassement > pire) {
                pire = depassement;
                pireAxe = a;
                pirePoint = k;
            }
        }
    }
    if (pire <= TOLERANCE_JOINT_PAS) {
        return true;
    }
    snprintf(message, taille,
             "ERROR_JOINT_PLUSIEURS_MOUVEMENTS (axe %u : %.2f deg au point %u, depart %.2f, arrivee %.2f). "
             "Un JOINT ne fait que depart -> arrivee : une matrice JOINT par mouvement",
             (unsigned)(pireAxe + 1), angleDe(pireAxe, positions[pirePoint * NB_AXES + pireAxe]),
             (unsigned)(pirePoint + 1), angleDe(pireAxe, positions[pireAxe]),
             angleDe(pireAxe, positions[dernier * NB_AXES + pireAxe]));
    return false;
}

/* Angles reçus en DEGRÉS au lieu de CENTIÈMES : anciennes versions de fonctionrasp.py,
   round(angle) au lieu de round(angle * 100). Le robot bougerait 100 fois trop peu (vu sur le
   robot : 15° demandés, 0,15° faits). Repéré à une trajectoire longue dont aucun axe ne
   s'écarte de 1° : à 1°/s au moins, le Raspberry ne prévoit jamais ça. L'axe 4 compte aussi
   (une rotation seule du plateau laisse les bras immobiles). */
bool verifierUnites(char *message, size_t taille)
{
    const double dureeMs = (rx.nbPoints - 1) * (double)rx.pasMs;
    if (dureeMs < UNITES_DUREE_MS) {
        return true;
    }
    double excursion = 0.0;                     // degrés, plus grand écart d'un axe à son départ
    for (size_t k = 1; k < rx.nbPoints; k++) {
        for (size_t a = 0; a < NB_AXES; a++) {
            excursion = max(excursion, fabs((double)positions[k * NB_AXES + a] - positions[a]) * 360.0 / pasParTour[a]);
        }
        excursion = max(excursion, fabs((double)theta4[k] - theta4[0]) / 100.0);
    }
    if (excursion >= UNITES_EXCURSION_DEG) {
        return true;
    }
    snprintf(message, taille,
             "ERROR_UNITES (%.0f ms pour %.2f deg au plus : angles attendus en CENTIEMES de degre, "
             "round(angle*100), ex. 1517 pour 15.17 deg)",
             dureeMs, excursion);
    return false;
}

/* Journal du PC : d'où part et où arrive la trajectoire reçue */
void journalExtremites()
{
    const size_t dernier = rx.nbPoints - 1;
    double a0[3], a1[3], p0[3], p1[3];
    for (int b = 0; b < 3; b++) {
        a0[b] = angleDe(b, positions[b]);
        a1[b] = angleDe(b, positions[dernier * NB_AXES + b]);
    }
    journal("   Depart (%.2f, %.2f, %.2f) deg -> arrivee (%.2f, %.2f, %.2f) deg ; axe 4 : %.2f -> %.2f deg", a0[0], a0[1],
            a0[2], a1[0], a1[1], a1[2], theta4[0] / 100.0, theta4[dernier] / 100.0);
    if (directe(a0, p0) && directe(a1, p1)) {
        journal("   Bride (%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f) mm", p0[0], p0[1], p0[2], p1[0], p1[1], p1[2]);
        if (repereUtilisateurActif) {
            double u0[3], u1[3];
            versRepereUtilisateur(p0, u0);
            versRepereUtilisateur(p1, u1);
            journal("   Repere utilisateur (%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f) mm", u0[0], u0[1], u0[2], u1[0],
                    u1[1], u1[2]);
        }
    }
}

/* Position (impulsions) d'un moteur à l'instant t (ms) : en ligne droite entre ses coins
   coins[0..n], atteints aux instants temps[0..n] ; avant le début, coins[0] ; après, coins[n] */
double positionA(const int32_t coins[], const double temps[], size_t n, double t)
{
    if (t <= temps[0]) {
        return coins[0];
    }
    for (size_t k = 0; k < n; k++) {
        if (t <= temps[k + 1]) {
            const double duree = temps[k + 1] - temps[k];
            const double f = (duree > 0.0) ? (t - temps[k]) / duree : 1.0;
            return coins[k] + f * (coins[k + 1] - coins[k]);
        }
    }
    return coins[n];
}

/* Distance (mm) du point p au segment [a, b] */
double distanceSegment(const double p[3], const double a[3], const double b[3])
{
    double ab[3], ap[3];
    double ab2 = 0.0, produit = 0.0;
    for (int k = 0; k < 3; k++) {
        ab[k] = b[k] - a[k];
        ap[k] = p[k] - a[k];
        ab2 += ab[k] * ab[k];
        produit += ab[k] * ap[k];
    }
    const double f = (ab2 > 0.0) ? constrain(produit / ab2, 0.0, 1.0) : 0.0;
    double d2 = 0.0;
    for (int k = 0; k < 3; k++) {
        const double e = ap[k] - f * ab[k];
        d2 += e * e;
    }
    return sqrt(d2);
}

/* LINEAIRE : plus grand écart (mm) entre la bride RÉELLE et le chemin demandé.
   Chaque moteur fait ses 16 segments à des tr/min entiers : il passe ses coins un peu en
   avance ou en retard (A6RSPlanif::segments). La bride réelle à un instant = cinématique
   directe des 3 positions réelles à cet instant ; on mesure sa distance au chemin demandé
   (la bride aux points reçus). Un décalage commun aux 3 moteurs laisse la bride SUR la
   ligne (un peu en avance ou en retard) : il ne compte pas. Ne tient pas compte du retard
   d'asservissement des moteurs (réglage des variateurs), seulement des tr/min entiers. */
constexpr size_t COINS_MAX = 2 * A6RS_MAX_SEGMENTS + 1;

/* Mouvement réel prévu du moteur a (impulsions aux instants temps[], en ligne droite entre
   deux) : 16 segments à des tr/min entiers, enchaînés (mode 4), ou chacun suivi d'une attente
   jusqu'à son instant prévu (mode 0, bus.attenteEntreSegments). nb : nombre de coins.
   false si un segment dépasserait la vitesse limite. */
bool modeleMoteur(const A6RSMouvement &m, size_t a, int32_t coins[COINS_MAX], double temps[COINS_MAX], size_t &nb)
{
    constexpr size_t NS = A6RS_MAX_SEGMENTS;
    int32_t points[NS + 1];
    points[0] = m.depart[a];
    for (size_t k = 0; k < NS; k++) {
        points[k + 1] = m.fins[a][k];
    }
    int32_t deplacements[NS];
    uint16_t vitesses[NS];
    uint32_t attentes[NS];
    double finsMs[NS];
    coins[0] = points[0];
    temps[0] = 0.0;
    nb = 1;
    if (!bus.attenteEntreSegments) {
        if (A6RSPlanif::segments(points, NS, pasParTour[a], m.dureeSegmentMs, VITESSE_LIMITE_RPM, deplacements,
                                 vitesses, finsMs) < 0.0) {
            return false;
        }
        for (size_t k = 0; k < NS; k++) {
            coins[nb] = points[k + 1];
            temps[nb++] = finsMs[k];
        }
        return true;
    }
    if (A6RSPlanif::segmentsAvecAttente(points, NS, pasParTour[a], m.dureeSegmentMs, VITESSE_LIMITE_RPM,
                                        RAMPE_SEGMENT_MS, bus.rampeJusqua1000Rpm, deplacements, vitesses, attentes,
                                        finsMs) < 0.0) {
        return false;
    }
    for (size_t k = 0; k < NS; k++) {
        coins[nb] = points[k + 1];              // fin du déplacement k
        temps[nb++] = finsMs[k];
        coins[nb] = points[k + 1];              // fin de son attente
        temps[nb++] = finsMs[k] + attentes[k];
    }
    return true;
}

double ecartLigneMm(const A6RSMouvement &m, double *finMs = nullptr)
{
    int32_t coins[NB_AXES][COINS_MAX];
    double temps[NB_AXES][COINS_MAX];
    size_t nb[NB_AXES];
    double fin = 0.0;
    for (size_t a = 0; a < NB_AXES; a++) {
        if (!modeleMoteur(m, a, coins[a], temps[a], nb[a])) {
            return 1e9;                         // vitesse limite dépassée (refusé avant ou après)
        }
        fin = max(fin, temps[a][nb[a] - 1]);
    }
    /* Chemin demandé : la bride aux points reçus, CHEMIN_MAX au plus (le dernier toujours) */
    static double chemin[CHEMIN_MAX][3];
    size_t nc = 0;
    const size_t saut = (rx.nbPoints + CHEMIN_MAX - 2) / (CHEMIN_MAX - 1);
    for (size_t k = 0; nc < CHEMIN_MAX; k += saut) {
        const size_t p = min(k, rx.nbPoints - 1);
        double angle[3];
        for (int b = 0; b < 3; b++) {
            angle[b] = angleDe(b, positions[p * NB_AXES + b]);
        }
        if (!directe(angle, chemin[nc])) {
            return 1e9;                         // configuration impossible (déjà refusé avant)
        }
        nc++;
        if (p == rx.nbPoints - 1) {
            break;
        }
    }
    /* Bride réelle à ECHANTILLONS_LIGNE + 1 instants, distance au chemin */
    double ecart = 0.0;
    for (size_t s = 0; s <= ECHANTILLONS_LIGNE; s++) {
        const double t = fin * s / ECHANTILLONS_LIGNE;
        double angle[3], p[3];
        for (int b = 0; b < 3; b++) {
            angle[b] = SENS[b] * (positionA(coins[b], temps[b], nb[b] - 1, t) - ZERO_PAS[b]) * 360.0 / pasParTour[b];
        }
        if (!directe(angle, p)) {
            return 1e9;
        }
        double distance = (nc == 1) ? distanceSegment(p, chemin[0], chemin[0]) : 1e9;
        for (size_t c = 0; c + 1 < nc; c++) {
            distance = min(distance, distanceSegment(p, chemin[c], chemin[c + 1]));
        }
        ecart = max(ecart, distance);
    }
    if (finMs) {
        *finMs = fin;                           // fin du dernier moteur, selon le modèle
    }
    return ecart;
}

/* Journal du PC, ligne imprécise : quels bras devraient tourner sous 1 tr/min (le minimum du
   variateur) et finissent donc trop tôt. Typique : un bras qui bouge à peine pendant la ligne. */
void journalBrasLents(const A6RSMouvement &m)
{
    if (bus.attenteEntreSegments) {
        return;                                 // avec attente, un bras lent reste à l'heure
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        int32_t coins[A6RS_MAX_SEGMENTS + 1];
        coins[0] = m.depart[a];
        for (size_t k = 0; k < A6RS_MAX_SEGMENTS; k++) {
            coins[k + 1] = m.fins[a][k];
        }
        int32_t deplacements[A6RS_MAX_SEGMENTS];
        uint16_t vitesses[A6RS_MAX_SEGMENTS];
        double finsMs[A6RS_MAX_SEGMENTS];
        if (A6RSPlanif::segments(coins, A6RS_MAX_SEGMENTS, pasParTour[a], m.dureeSegmentMs, VITESSE_LIMITE_RPM,
                                 deplacements, vitesses, finsMs) < 0.0) {
            continue;
        }
        unsigned lents = 0;
        for (size_t k = 0; k < A6RS_MAX_SEGMENTS; k++) {
            const double voulue = abs(deplacements[k]) * 60000.0 / ((double)pasParTour[a] * m.dureeSegmentMs);
            lents += (deplacements[k] != 0 && voulue < 1.0) ? 1 : 0;
        }
        if (lents > 0) {
            journal("   Bras %u : %u segments sur 16 demandent moins de 1 tr/min (minimum du variateur) : fini a %.0f ms "
                    "au lieu de %lu", (unsigned)(a + 1), lents, finsMs[A6RS_MAX_SEGMENTS - 1],
                    (unsigned long)(A6RS_MAX_SEGMENTS * m.dureeSegmentMs));
        }
    }
}

void accepterMatrice(Source source);

void terminerMatrice(Source source)
{
    rx.active = false;
    journal("%s -> Teensy : END_MATRIX (%u points, pas %ld ms)", nomSource(source), (unsigned)rx.nbPoints,
            (long)rx.pasMs);
    if (rx.erreur[0] != '\0') {
        repondre(source, rx.erreur);
        return;
    }
    if (rx.nbPoints < 2) {
        repondre(source, "ERROR_2_POINTS_MINIMUM");
        return;
    }
    if (!rx.typeConnu) {
        repondre(source, "ERROR_TYPE_MANQUANT (TYPE JOINT ou TYPE LINEAIRE avant START_MATRIX)");
        return;
    }
    accepterMatrice(source);
}

/* Trajectoire complète dans positions[] (rx.type, rx.nbPoints, rx.pasMs) : vérifiée, puis
   lancée ou mise en file. Une seule réponse : MATRIX_DONE ou ERROR_... */
void accepterMatrice(Source source)
{
    char message[192];
    if (etat != EtatRobot::PRET) {
        snprintf(message, sizeof(message), "ERROR_ROBOT_PAS_PRET : %s", raison);
        repondre(source, message);
        return;
    }
    if (arretDemande) {
        repondre(source, "ERROR_ARRET_DEMANDE (stop() en cours : les moteurs vont etre coupes, puis start())");
        return;
    }
    journalExtremites();
    if (!verifierUnites(message, sizeof(message))) {
        repondre(source, message);
        return;
    }
    if (!verifierTrajectoire(message, sizeof(message))) {
        repondre(source, message);
        return;
    }
    if (rx.type == TypeMouvement::JOINT && !verifierJoint(message, sizeof(message))) {
        repondre(source, message);
        return;
    }
    int32_t depart[4];
    if (!departAttendu(depart)) {
        snprintf(message, sizeof(message), "ERROR_LECTURE_POSITIONS : %s", erreurBus());
        repondre(source, message);
        return;
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        if (abs(positions[a] - depart[a]) > bus.ecartDepartMax) {
            snprintf(message, sizeof(message),
                     "ERROR_DEPART (axe %u : le robot sera a %.2f deg, la matrice part de %.2f deg)", (unsigned)(a + 1),
                     angleDe(a, depart[a]), angleDe(a, positions[a]));
            repondre(source, message);
            return;
        }
    }
    /* Axe 4 : servo prêt s'il doit tourner, et départ de θ4 là où sera le servo */
    static Mouvement mv;                        // ~1 ko : pas sur la pile
    mv = Mouvement();
    preparerProfilAxe4(mv.axe4);
    const bool axe4Utilisable = (mv.axe4.bouge || axe4.pret) && axe4Pret();
    if (mv.axe4.bouge && !axe4Utilisable) {
        snprintf(message, sizeof(message), "ERROR_AXE4_PAS_PRET (servo de rotation : %s)", axe4.raison);
        repondre(source, message);
        return;
    }
    if (axe4Utilisable) {
        double depart4;
        if (!departAttenduAxe4(depart4)) {
            snprintf(message, sizeof(message), "ERROR_LECTURE_POSITIONS (axe 4 : %s)", axe4Dxl.erreur());
            repondre(source, message);
            return;
        }
        if (fabs(theta4[0] / 100.0 - depart4) > AXE4_ECART_DEPART_DEG) {
            snprintf(message, sizeof(message),
                     "ERROR_DEPART (axe 4 : le robot sera a %.2f deg, la matrice part de %.2f deg)", depart4,
                     theta4[0] / 100.0);
            repondre(source, message);
            return;
        }
    }
    mv.brasBougent = false;
    for (size_t k = 1; k < rx.nbPoints && !mv.brasBougent; k++) {
        for (size_t a = 0; a < NB_AXES; a++) {
            mv.brasBougent = mv.brasBougent || positions[k * NB_AXES + a] != positions[a];
        }
    }
    A6RSMouvement &m = mv.bras;
    if (!mv.brasBougent) {
        /* Rotation seule : les variateurs n'ont rien à faire */
        m.type = rx.type;
        m.n = NB_AXES;
        memcpy(m.depart, positions, NB_AXES * sizeof(int32_t));
        memcpy(m.cibles, positions, NB_AXES * sizeof(int32_t));
        m.dureeMs = (rx.nbPoints - 1) * (double)rx.pasMs;
        if (!mv.axe4.bouge) {
            repondre(source, "MATRIX_DONE");
            journal("   Rien ne bouge dans cette matrice : rien a faire");
            return;
        }
        journal("   Rotation seule (bras immobiles)");
    } else {
        if (!A6RSPlanif::preparerMouvement(rx.type, positions, rx.nbPoints, NB_AXES, rx.pasMs, pasParTour,
                                           VITESSE_LIMITE_RPM, m)) {
            repondre(source, "ERROR_TRAJECTOIRE_TROP_COURTE (16 ms au moins)");
            return;
        }
        /* JOINT aussi en 16 segments (bus.jointEnSegments) : les moteurs suivent les points reçus et
           restent synchronisés ; seuls les JOINT de moins de 16 ms restent un trapèze par moteur */
        const bool enSegments = rx.type == TypeMouvement::LINEAIRE || (bus.jointEnSegments && m.dureeSegmentMs > 0);
        bool vitesseOk = !(enSegments && m.ecartMaxMs < 0.0);
        for (size_t a = 0; a < NB_AXES && vitesseOk && enSegments && bus.attenteEntreSegments; a++) {
            int32_t coins[COINS_MAX];           // avec attente : vitesses un peu plus hautes
            double temps[COINS_MAX];
            size_t nb;
            vitesseOk = modeleMoteur(m, a, coins, temps, nb);
        }
        if (!vitesseOk) {
            snprintf(message, sizeof(message), "ERROR_VITESSE (un segment depasse %u tr/min)", VITESSE_LIMITE_RPM);
            repondre(source, message);
            return;
        }
        double finModeleMs = 0.0;               // fin prévue du dernier moteur (tr/min entiers, rampes)
        if (rx.type == TypeMouvement::JOINT && enSegments) {
            const double ecartMm = ecartLigneMm(m, &finModeleMs);
            journal("   Joint en 16 segments%s : bride a %.1f mm au plus du chemin prevu ; fin prevue a %.0f ms (%.0f "
                    "demandees)",
                    bus.attenteEntreSegments ? " avec attente" : "", ecartMm, finModeleMs, m.dureeMs);
        }
        if (rx.type == TypeMouvement::LINEAIRE) {
            const double ecartMm = ecartLigneMm(m, &finModeleMs);
            journal("   Ligne%s : bride a %.2f mm au plus du chemin ; fin prevue a %.0f ms (%.0f demandees)",
                    bus.attenteEntreSegments ? " avec attente" : "", ecartMm, finModeleMs, m.dureeMs);
            if (ecartMm > ECART_LIGNE_MAX_MM) {
                /* Plus refusée (demande de l'équipe) : seulement signalée sur le PC */
                journal("   ATTENTION : ligne imprecise (%.1f mm > %.1f) : bras trop lents pour les tr/min entiers du "
                        "variateur. Faite quand meme.", ecartMm, ECART_LIGNE_MAX_MM);
                journalBrasLents(m);
            }
        }
    }
    if (mv.axe4.bouge) {
        journal("   Axe 4 : tourne avec les bras, %u points gardes sur %u", (unsigned)mv.axe4.n, (unsigned)rx.nbPoints);
    }
    if (!enMouvement() && fileTaille == 0) {
        if (!lancer(mv)) {
            char texte[128];
            versAscii(erreurBus(), texte, sizeof(texte));
            snprintf(message, sizeof(message), "ERROR_LANCEMENT : %s", texte);
            repondre(source, message);
            dernierControleMs = 0;              // contrôle des variateurs tout de suite
            return;
        }
        repondre(source, "MATRIX_DONE");
        journal("   Mouvement %s lance : %u points, %.0f ms", nomType(m.type), (unsigned)rx.nbPoints, m.dureeMs);
        return;
    }
    if (!ajouterAFile(mv)) {
        repondre(source, "ERROR_FILE_PLEINE (attendre la fin des mouvements en cours)");
        return;
    }
    repondre(source, "MATRIX_DONE");
    journal("   Mouvement %s mis en file (%u en attente)", nomType(m.type), (unsigned)fileTaille);
}

/* ------------------------- Homing ------------------------- */

void remettreCouple();
bool alimenterServos(bool pinceAussi, bool axe4Aussi, char *message, size_t taille);

/* Mouvement JOINT vers la pose de homing (homingDeg), depuis la position actuelle ou, si des
   mouvements sont en cours, depuis la fin du dernier : les fonctions du Raspberry rendent la
   main dès qu'un mouvement est lancé, homing() peut donc arriver pendant le précédent.
   Le codeur est absolu (zéro réglé au variateur) : pas de recherche d'origine.
   Le Teensy fabrique la liste de points comme le ferait le Raspberry (un point toutes les
   HOMING_PAS_MS, profil trapézoïdal, les 3 bras partent et arrivent ensemble), puis la
   traite comme une matrice reçue : mêmes vérifications, même lancement. */
void lancerHoming(Source source)
{
    journal("%s -> Teensy : HOMING", nomSource(source));
    if (coupleCoupe && coupeParArret) {
        remettreCouple();                       // start() après stop() ; jamais après off (il faut on)
    }
    char message[192];
    if (etat != EtatRobot::PRET) {
        snprintf(message, sizeof(message), "ERROR_ROBOT_PAS_PRET : %s", raison);
        repondre(source, message);
        return;
    }
    if (rx.active) {
        repondre(source, "ERROR_HOMING (une matrice est en cours de reception)");
        return;
    }
    /* start() après stop() ou SERVO_OFF : pince et axe 4 remis sous couple, l'axe 4 revient à 0 */
    if (pince.coupee || axe4.coupe) {
        char raisonServo[192];
        if (alimenterServos(pince.coupee, axe4.coupe, raisonServo, sizeof(raisonServo))) {
            journal("   Pince et axe 4 remis sous couple");
        } else {
            journal("   Remise sous couple incomplete : %s", raisonServo);
        }
    }
    int32_t depart[NB_AXES];
    if (!departAttendu(depart)) {
        snprintf(message, sizeof(message), "ERROR_LECTURE_POSITIONS : %s", erreurBus());
        repondre(source, message);
        return;
    }
    /* Axe 4 : ramené à homingAxe4Deg avec les bras. Servo absent : homing des bras seuls. */
    double depart4 = homingAxe4Deg;
    if (!axe4Pret()) {
        journal("   Axe 4 pas pret (%s) : homing des bras seuls", axe4.raison);
    } else if (!departAttenduAxe4(depart4)) {
        snprintf(message, sizeof(message), "ERROR_LECTURE_POSITIONS (axe 4 : %s)", axe4Dxl.erreur());
        repondre(source, message);
        return;
    }
    int32_t cible[NB_AXES];
    double distanceMax = fabs(homingAxe4Deg - depart4);   // degrés, l'axe qui a le plus à faire
    for (size_t a = 0; a < NB_AXES; a++) {
        cible[a] = A6RSPlanif::impulsionsDepuisAngle(homingDeg[a], ZERO_PAS[a], SENS[a], pasParTour[a]);
        distanceMax = max(distanceMax, fabs(homingDeg[a] - angleDe(a, depart[a])));
    }
    const double tMin = max(HOMING_DUREE_MIN_S,
                            A6RSPlanif::tempsMinTrapeze(distanceMax, HOMING_VITESSE_DEG_S, HOMING_ACCEL_DEG_S2));
    const size_t intervalles = (size_t)ceil(tMin * 1000.0 / HOMING_PAS_MS);
    if (intervalles + 1 > MAX_POINTS) {
        repondre(source, "ERROR_HOMING (mouvement trop long)");
        return;
    }
    const double T = intervalles * HOMING_PAS_MS / 1000.0;
    for (size_t k = 0; k <= intervalles; k++) {
        /* Même fraction du trajet pour les 4 axes à chaque instant */
        const double fraction = (distanceMax > 0.0)
            ? A6RSPlanif::profilTrapeze(k * HOMING_PAS_MS / 1000.0, distanceMax, T, HOMING_ACCEL_DEG_S2) / distanceMax
            : 1.0;
        for (size_t a = 0; a < NB_AXES; a++) {
            positions[k * NB_AXES + a] = depart[a] + (int32_t)lround((cible[a] - depart[a]) * fraction);
        }
        theta4[k] = (int32_t)lround((depart4 + (homingAxe4Deg - depart4) * fraction) * 100.0);
    }
    journal("   Homing : (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f) deg, axe 4 %.2f -> %.2f deg, en %.2f s (%u points)",
            angleDe(0, depart[0]), angleDe(1, depart[1]), angleDe(2, depart[2]), homingDeg[0], homingDeg[1],
            homingDeg[2], depart4, homingAxe4Deg, T, (unsigned)(intervalles + 1));
    rx = Reception();                           // rx.active reste false : rien n'est en réception
    rx.source = source;
    rx.typeConnu = true;
    rx.type = TypeMouvement::JOINT;
    rx.nbPoints = intervalles + 1;
    rx.pasMs = HOMING_PAS_MS;
    accepterMatrice(source);
}

/* Lit exactement n nombres finis séparés par des espaces */
bool lireNombres(const char *texte, double v[], int n)
{
    for (int k = 0; k < n; k++) {
        char *fin;
        v[k] = strtod(texte, &fin);
        if (fin == texte || (*fin != ' ' && *fin != '\0') || !isfinite(v[k])) {
            return false;
        }
        texte = fin;
    }
    while (*texte == ' ') {
        texte++;
    }
    return *texte == '\0';
}

/* SET_HOMING x y z t4 (arguments : le texte après le mot SET_HOMING) : pose visée par les
   prochains HOMING. Rien ne bouge ; une pose refusée laisse l'ancienne en place. */
void commandeSetHoming(Source source, const char *arguments)
{
    journal("%s -> Teensy : SET_HOMING%s", nomSource(source), arguments);
    double v[4];                                // x, y, z (mm), θ4 (degrés)
    if (!lireNombres(arguments, v, 4)) {
        repondre(source, "ERROR_SET_HOMING (4 nombres attendus : SET_HOMING x y z t4)");
        return;
    }
    char message[192];
    if (v[3] < AXE4_MIN_DEG || v[3] > AXE4_MAX_DEG) {
        snprintf(message, sizeof(message), "ERROR_SET_HOMING (butee : axe 4 a %.2f deg, [%.0f, %.0f])", v[3],
                 AXE4_MIN_DEG, AXE4_MAX_DEG);
        repondre(source, message);
        return;
    }
    if (!dansCadre(v)) {
        snprintf(message, sizeof(message),
                 "ERROR_SET_HOMING (hors du cadre : x %.0f a %.0f, y %.0f a %.0f, z %.0f a %.0f mm)", CADRE_MIN_MM[0],
                 CADRE_MAX_MM[0], CADRE_MIN_MM[1], CADRE_MAX_MM[1], CADRE_MIN_MM[2], CADRE_MAX_MM[2]);
        repondre(source, message);
        return;
    }
    /* Angles des bras, puis retour par la cinématique directe : elle doit redonner la pose */
    double angle[3], p[3];
    if (!inverse(v, angle) || !directe(angle, p) || fabs(p[0] - v[0]) > 0.01 || fabs(p[1] - v[1]) > 0.01
        || fabs(p[2] - v[2]) > 0.01) {
        repondre(source, "ERROR_SET_HOMING (pose hors de portee des bras)");
        return;
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        if (angle[a] < ANGLE_MIN_DEG[a] || angle[a] > ANGLE_MAX_DEG[a]) {
            snprintf(message, sizeof(message), "ERROR_SET_HOMING (butee : bras %u a %.2f deg, [%.0f, %.0f])",
                     (unsigned)(a + 1), angle[a], ANGLE_MIN_DEG[a], ANGLE_MAX_DEG[a]);
            repondre(source, message);
            return;
        }
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        homingDeg[a] = angle[a];
    }
    homingAxe4Deg = v[3];
    repondre(source, "HOMING_SET");
    journal("   Homing : bride (%.1f, %.1f, %.1f) mm = bras (%.2f, %.2f, %.2f) deg, axe 4 %.2f deg, jusqu'au redemarrage "
            "du Teensy", v[0], v[1], v[2], angle[0], angle[1], angle[2], v[3]);
}

/* ------------------------- Repère utilisateur ------------------------- */

/* SET_FRAME x y z rz : repère utilisateur gardé et actif. Rien ne bouge. */
void commandeSetFrame(Source source, const char *arguments)
{
    journal("%s -> Teensy : SET_FRAME%s", nomSource(source), arguments);
    double v[4];
    if (!lireNombres(arguments, v, 4)) {
        repondre(source, "ERROR_SET_FRAME (4 nombres attendus : SET_FRAME x y z rz)");
        return;
    }
    memcpy(repereUtilisateur, v, sizeof(repereUtilisateur));
    repereConnu = true;
    repereUtilisateurActif = true;
    repondre(source, "FRAME_SET");
}

/* USE_FRAME ROBOT ou USE_FRAME USER */
void commandeUseFrame(Source source, const char *nom)
{
    journal("%s -> Teensy : USE_FRAME %s", nomSource(source), nom);
    const bool utilisateur = strcmp(nom, "USER") == 0;
    if (!utilisateur && strcmp(nom, "ROBOT") != 0) {
        repondre(source, "ERROR_USE_FRAME (ROBOT ou USER attendu)");
    } else if (utilisateur && !repereConnu) {
        repondre(source, "ERROR_USE_FRAME (aucun repere utilisateur depuis le demarrage du Teensy : creer_repere_utilisateur())");
    } else {
        repereUtilisateurActif = utilisateur;
        repondre(source, "FRAME_USED");
    }
}

void commandeGetFrame(Source source)
{
    journal("%s -> Teensy : GET_FRAME", nomSource(source));
    const char *actif = repereUtilisateurActif ? "USER" : "ROBOT";
    char message[192];
    if (repereConnu) {
        snprintf(message, sizeof(message), "FRAME %s %.6f %.6f %.6f %.6f", actif, repereUtilisateur[0],
                 repereUtilisateur[1], repereUtilisateur[2], repereUtilisateur[3]);
    } else {
        snprintf(message, sizeof(message), "FRAME %s", actif);
    }
    repondre(source, message);
}

/* ------------------------- Outil ------------------------- */

/* SET_TOOL x y z : outil gardé et actif. Rien ne bouge. */
void commandeSetTool(Source source, const char *arguments)
{
    journal("%s -> Teensy : SET_TOOL%s", nomSource(source), arguments);
    double v[3];
    if (!lireNombres(arguments, v, 3)) {
        repondre(source, "ERROR_SET_TOOL (3 nombres attendus : SET_TOOL x y z)");
        return;
    }
    for (int k = 0; k < 3; k++) {
        if (fabs(v[k]) > OUTIL_MAX_MM) {
            repondre(source, "ERROR_SET_TOOL (pointe a plus de 500 mm de la bride)");
            return;
        }
    }
    memcpy(outil, v, sizeof(outil));
    outilConnu = true;
    outilActif = true;
    repondre(source, "TOOL_SET");
    journal("   Outil : pointe a x %.2f  y %.2f  z %.2f mm de la bride, actif jusqu'au redemarrage du Teensy", v[0], v[1],
            v[2]);
}

/* USE_TOOL BRIDE ou USE_TOOL OUTIL */
void commandeUseTool(Source source, const char *nom)
{
    journal("%s -> Teensy : USE_TOOL %s", nomSource(source), nom);
    const bool avecOutil = strcmp(nom, "OUTIL") == 0;
    if (!avecOutil && strcmp(nom, "BRIDE") != 0) {
        repondre(source, "ERROR_USE_TOOL (BRIDE ou OUTIL attendu)");
    } else if (avecOutil && !outilConnu) {
        repondre(source, "ERROR_USE_TOOL (aucun outil depuis le demarrage du Teensy : creer_repere_outil())");
    } else {
        outilActif = avecOutil;
        repondre(source, "TOOL_USED");
    }
}

void commandeGetTool(Source source)
{
    journal("%s -> Teensy : GET_TOOL", nomSource(source));
    const char *actif = outilActif ? "OUTIL" : "BRIDE";
    char message[160];
    if (outilConnu) {
        snprintf(message, sizeof(message), "TOOL %s %.6f %.6f %.6f", actif, outil[0], outil[1], outil[2]);
    } else {
        snprintf(message, sizeof(message), "TOOL %s", actif);
    }
    repondre(source, message);
}

/* ------------------------- Pince ------------------------- */

/* Trouve la pince et la règle : mode 5, force, vitesse, puis couple (en tenant sa position). Le mode
   ne se change que couple coupé : une pince déjà sous couple dans un autre mode n'est pas touchée
   (elle lâcherait sa pièce). */
bool preparerPince()
{
    uint16_t modele;
    uint32_t mode, couple, limite, position;
    if (!pinceDxl.ping(modele) || !pinceDxl.lire(DXL::MODE, 1, mode) || !pinceDxl.lire(DXL::COUPLE, 1, couple)
        || !pinceDxl.lire(DXL::LIMITE_COURANT, 2, limite)) {
        snprintf(pince.raison, sizeof(pince.raison), "%s", pinceDxl.erreur());
        return pince.prete = false;
    }
    if (mode != 5 && couple) {
        snprintf(pince.raison, sizeof(pince.raison), "sous couple en mode %lu : couper son couple (test_dynamixel : off)",
                 (unsigned long)mode);
        return pince.prete = false;
    }
    const uint32_t courant = (uint32_t)lround(limite * FORCE_PINCE_POURCENT / 100.0);
    if ((mode != 5 && !pinceDxl.ecrire(DXL::MODE, 1, 5)) || !pinceDxl.ecrire(DXL::COURANT_MAX, 2, courant)
        || !pinceDxl.ecrire(DXL::VITESSE, 4, VITESSE_PINCE) || !pinceDxl.ecrire(DXL::ACCELERATION, 4, ACCELERATION_PINCE)
        || (!couple && !(pinceDxl.lire(DXL::POSITION, 4, position) && pinceDxl.ecrire(DXL::CONSIGNE, 4, position)
                         && pinceDxl.ecrire(DXL::COUPLE, 1, 1)))) {
        snprintf(pince.raison, sizeof(pince.raison), "%s", pinceDxl.erreur());
        return pince.prete = false;
    }
    pince.raison[0] = '\0';
    pince.coupee = false;                       // OPEN / CLOSE après SERVO_OFF : remise sous couple
    journal("Pince prete : ID %u, modele %u, force %.0f %% (%lu sur %lu)", pinceDxl.id, modele, FORCE_PINCE_POURCENT,
            (unsigned long)courant, (unsigned long)limite);
    return pince.prete = true;
}

/* Lance OPEN / CLOSE. false : rien n'est lancé, la raison est dans message */
bool commanderPince(bool ouvrir, long pourcentage, char *message, size_t taille)
{
    const char *action = ouvrir ? "OPEN" : "CLOSE";
    uint32_t erreurMateriel = 0, couple = 0, position = 0;
    if (isnan(ANGLE_PINCE_OUVERTE_DEG) || isnan(ANGLE_PINCE_FERMEE_DEG)) {
        snprintf(message, taille, "ERROR %s : ANGLES DE LA PINCE A MESURER (ANGLE_PINCE_... dans main.cpp)", action);
        return false;
    }
    if (!pince.prete && !preparerPince()) {
        snprintf(message, taille, "ERROR %s : PINCE : %s", action, pince.raison);
        return false;
    }
    if (!pinceDxl.lire(DXL::ERREUR_MATERIEL, 1, erreurMateriel) || !pinceDxl.lire(DXL::COUPLE, 1, couple)) {
        pince.prete = false;
        snprintf(message, taille, "ERROR %s : PINCE : %s", action, pinceDxl.erreur());
        return false;
    }
    if (erreurMateriel) {
        snprintf(message, taille, "ERROR %s : PINCE EN ERREUR MATERIELLE %lu (32 surcharge, 4 chaleur) : la redemarrer",
                 action, (unsigned long)erreurMateriel);
        return false;
    }
    /* Position entre les deux angles, comme OuverturePince.cpp : 0 = fermée, 1 = ouverte */
    const double ouverture = ouvrir ? pourcentage / 100.0 : 1.0 - pourcentage / 100.0;
    const double angle = ANGLE_PINCE_FERMEE_DEG + ouverture * (ANGLE_PINCE_OUVERTE_DEG - ANGLE_PINCE_FERMEE_DEG);
    pince.cible = (uint32_t)constrain(lround(angle * 4096.0 / 360.0), 0L, 4095L);
    if ((!couple && !(pinceDxl.lire(DXL::POSITION, 4, position) && pinceDxl.ecrire(DXL::CONSIGNE, 4, position)
                      && pinceDxl.ecrire(DXL::COUPLE, 1, 1)))
        || !pinceDxl.ecrire(DXL::CONSIGNE, 4, pince.cible)) {
        pince.prete = false;
        snprintf(message, taille, "ERROR %s : PINCE : %s", action, pinceDxl.erreur());
        return false;
    }
    if (pince.enCours && pince.attendReponse) {
        journal("   Pince : commande precedente remplacee (sa reponse ne sera pas envoyee)");
    }
    pince.enCours = true;
    pince.fermeture = !ouvrir;
    pince.debutMs = pince.immobileMs = pince.dernierControleMs = millis();
    pince.derniere = INT32_MAX;
    journal("   Pince : %s %ld %% -> %.1f deg", action, pourcentage, angle);
    return true;
}

/* Pendant un OPEN / CLOSE : arrivée, ou arrêt sur la pièce, puis la réponse au demandeur */
void suivrePince()
{
    if (!pince.enCours || millis() - pince.dernierControleMs < 20) {
        return;
    }
    pince.dernierControleMs = millis();
    const char *action = pince.fermeture ? "CLOSE" : "OPEN";
    char message[160] = "";
    uint32_t bouge = 0, position = 0, erreurMateriel = 0;
    if (!pinceDxl.lire(DXL::EN_MOUVEMENT, 1, bouge) || !pinceDxl.lire(DXL::POSITION, 4, position)) {
        pince.prete = false;
        snprintf(message, sizeof(message), "ERROR %s : PINCE : %s", action, pinceDxl.erreur());
    } else {
        if (abs((int32_t)position - pince.derniere) > 2) {
            pince.derniere = (int32_t)position;
            pince.immobileMs = millis();
        }
        const bool bloquee = bouge && millis() - pince.immobileMs > PINCE_IMMOBILE_MS;
        const double deg = (int32_t)position * 360.0 / 4096.0;
        if (bouge && !bloquee && millis() - pince.debutMs < PINCE_DUREE_MAX_MS) {
            return;                             // encore en route
        }
        if (pinceDxl.lire(DXL::ERREUR_MATERIEL, 1, erreurMateriel) && erreurMateriel) {
            snprintf(message, sizeof(message), "ERROR %s : PINCE EN ERREUR MATERIELLE %lu (32 surcharge, 4 chaleur)", action,
                     (unsigned long)erreurMateriel);
        } else if (bloquee && pince.fermeture) {
            journal("   Pince : piece serree a %.1f deg (consigne %.1f deg)", deg, pince.cible * 360.0 / 4096.0);
        } else if (bloquee) {
            snprintf(message, sizeof(message), "ERROR OPEN : PINCE BLOQUEE A %.1f DEG (consigne %.1f)", deg,
                     pince.cible * 360.0 / 4096.0);
        } else if (bouge) {
            snprintf(message, sizeof(message), "ERROR %s : PINCE PAS ARRIVEE EN %.1f S", action, PINCE_DUREE_MAX_MS / 1000.0);
        } else {
            journal("   Pince : %s fini a %.1f deg en %lu ms", action, deg, (unsigned long)(millis() - pince.debutMs));
        }
    }
    pince.enCours = false;
    if (pince.attendReponse) {
        pince.attendReponse = false;
        repondre(pince.source, message[0] ? message : pince.reponse);
    } else if (message[0]) {
        journal("   %s", message);
    }
}

void commandePince(Source source, const char *texte)
{
    const bool ouvrir = strncmp(texte, "OPEN ", 5) == 0;
    const char *action = ouvrir ? "OPEN" : "CLOSE";
    const char *nombre = texte + (ouvrir ? 5 : 6);
    char *fin;
    errno = 0;
    const long pourcentage = strtol(nombre, &fin, 10);
    while (*fin == ' ') {
        fin++;
    }
    char reponse[160];
    if (fin == nombre || *fin != '\0' || errno == ERANGE || pourcentage < 0 || pourcentage > 100) {
        snprintf(reponse, sizeof(reponse), "ERROR %s : POURCENTAGE ENTRE 0 ET 100 ATTENDU", action);
    } else if (commanderPince(ouvrir, pourcentage, reponse, sizeof(reponse))) {
        /* Réponse à la fin du mouvement (suivrePince) : le Raspberry sait que la pièce est prise */
        pince.attendReponse = true;
        pince.source = source;
        snprintf(pince.reponse, sizeof(pince.reponse), "OK %s %ld", action, pourcentage);
        return;
    }
    repondre(source, reponse);
}

/* ------------------------- Couple de la pince et de l'axe 4 ------------------------- */

/* Couple coupé exprès : servo libre, il se tourne à la main (la pince lâche sa pièce ; l'axe 4 est
   vertical, rien ne tombe). Pas remis tout seul : SERVO_ON, HOMING (start()), ou OPEN / CLOSE pour
   la pince. false (raison dans message) si un servo demandé ne répond pas ; il est quand même
   marqué coupé. */
bool couperServos(bool coupePince, bool coupeAxe4, const char *pourquoi, char *message, size_t taille)
{
    message[0] = '\0';
    if (coupePince) {
        if (pince.enCours && pince.attendReponse) {
            repondre(pince.source, "ERROR PINCE : COUPLE COUPE (SERVO_OFF) AVANT LA FIN");
        }
        pince.enCours = pince.attendReponse = false;
        pince.prete = false;
        pince.coupee = true;
        snprintf(pince.raison, sizeof(pince.raison), "couple coupe (%s) : SERVO_ON, start() ou OPEN / CLOSE", pourquoi);
        if (!pinceDxl.ecrire(DXL::COUPLE, 1, 0)) {
            snprintf(message, taille, "pince : %s", pinceDxl.erreur());
        }
    }
    if (coupeAxe4) {
        axe4.actif = false;
        axe4.pret = false;
        axe4.coupe = true;
        snprintf(axe4.raison, sizeof(axe4.raison), "couple coupe (%s) : SERVO_ON ou start()", pourquoi);
        if (!axe4Dxl.ecrire(DXL::COUPLE, 1, 0)) {
            const size_t n = strlen(message);
            snprintf(message + n, taille - n, "%saxe 4 : %s", n ? " ; " : "", axe4Dxl.erreur());
        }
    }
    journal("   Couple coupe (%s) :%s%s, servos libres%s%s", pourquoi, coupePince ? " pince" : "", coupeAxe4 ? " axe 4" : "",
            message[0] ? " ; sans reponse : " : "", message);
    return message[0] == '\0';
}

/* Remise sous couple, là où ils sont (réglage complet du servo). false (raison dans message) si un
   servo demandé n'est pas prêt : absent, en erreur, ou axe 4 trop loin de son zéro. */
bool alimenterServos(bool pinceAussi, bool axe4Aussi, char *message, size_t taille)
{
    message[0] = '\0';
    if (pinceAussi && !preparerPince()) {
        snprintf(message, taille, "pince : %s", pince.raison);
    }
    if (axe4Aussi) {
        axe4.coupe = false;
        if (!preparerAxe4()) {
            const size_t n = strlen(message);
            snprintf(message + n, taille - n, "%saxe 4 : %s", n ? " ; " : "", axe4.raison);
        }
    }
    return message[0] == '\0';
}

/* SERVO_OFF TOUS | PINCE | AXE4 : couple coupé (refusé pendant un mouvement ou un OPEN / CLOSE).
   SERVO_ON  TOUS | PINCE | AXE4 : remis sous couple. Les bras ne sont pas concernés. */
void commandeServos(Source source, const char *texte)
{
    journal("%s -> Teensy : %s", nomSource(source), texte);
    const bool couper = strncmp(texte, "SERVO_OFF ", 10) == 0;
    const char *cible = texte + (couper ? 10 : 9);
    const bool tous = strcmp(cible, "TOUS") == 0;
    const bool pourPince = tous || strcmp(cible, "PINCE") == 0;
    const bool pourAxe4 = tous || strcmp(cible, "AXE4") == 0;
    char raisonServo[192], message[256];
    if (!pourPince && !pourAxe4) {
        snprintf(message, sizeof(message), "ERROR_%s (TOUS, PINCE ou AXE4 attendu)", couper ? "SERVO_OFF" : "SERVO_ON");
    } else if (couper && (enMouvement() || fileTaille > 0 || pince.enCours)) {
        snprintf(message, sizeof(message), "ERROR_SERVO_OFF (mouvement en cours : attendre la fin)");
    } else if (couper) {
        if (couperServos(pourPince, pourAxe4, "SERVO_OFF", raisonServo, sizeof(raisonServo))) {
            snprintf(message, sizeof(message), "SERVO_OFF_DONE");
        } else {
            snprintf(message, sizeof(message), "ERROR_SERVO_OFF (%s)", raisonServo);
        }
    } else if (alimenterServos(pourPince, pourAxe4, raisonServo, sizeof(raisonServo))) {
        snprintf(message, sizeof(message), "SERVO_ON_DONE");
    } else {
        snprintf(message, sizeof(message), "ERROR_SERVO_ON (%s)", raisonServo);
    }
    repondre(source, message);
}

/* ------------------------- Commandes ------------------------- */

void afficherEtat()
{
    if (!Serial) {
        return;
    }
    const char *nom = etat == EtatRobot::PRET ? "PRET" : (etat == EtatRobot::DEFAUT ? "DEFAUT" : "DEMARRAGE");
    journal("Etat : %s%s%s ; mouvement %s ; %u en file%s%s", nom, raison[0] ? " : " : "", raison,
            enMouvement() ? "en cours" : "aucun", (unsigned)fileTaille, erreurASignaler[0] ? " ; a signaler : " : "",
            erreurASignaler);
    if (repereConnu) {
        journal("   Repere actif : %s (utilisateur : origine %.1f %.1f %.1f mm, axe X a %.1f deg)",
                repereUtilisateurActif ? "UTILISATEUR" : "ROBOT", repereUtilisateur[0], repereUtilisateur[1],
                repereUtilisateur[2], repereUtilisateur[3]);
    } else {
        journal("   Repere actif : ROBOT (pas de repere utilisateur)");
    }
    if (outilConnu) {
        journal("   Outil actif : %s (pointe a x %.1f  y %.1f  z %.1f mm de la bride)", outilActif ? "OUTIL" : "BRIDE",
                outil[0], outil[1], outil[2]);
    } else {
        journal("   Outil actif : BRIDE (pas d'outil)");
    }
    uint32_t pincePos = 0, pinceTemp = 0;
    if (pince.prete && pinceDxl.lire(DXL::POSITION, 4, pincePos) && pinceDxl.lire(DXL::TEMPERATURE, 1, pinceTemp)) {
        journal("   Pince : prete, a %.1f deg, %lu C%s", (int32_t)pincePos * 360.0 / 4096.0, (unsigned long)pinceTemp,
                isnan(ANGLE_PINCE_OUVERTE_DEG) || isnan(ANGLE_PINCE_FERMEE_DEG) ? " (angles a mesurer dans main.cpp)" : "");
    } else {
        journal("   Pince : pas prete (%s)", pince.prete ? pinceDxl.erreur() : pince.raison);
    }
    double deg4;
    if (lireAxe4(deg4)) {
        journal("   Axe 4 : pret, theta4 = %.2f deg (butees %.0f / %.0f)%s", deg4, AXE4_MIN_DEG, AXE4_MAX_DEG,
                axe4.actif ? ", en rotation" : "");
    } else {
        journal("   Axe 4 : pas pret (%s)", axe4.pret ? axe4Dxl.erreur() : axe4.raison);
    }
    int32_t pos[4];
    if (pasParTour[0] > 0 && bus.lirePositions(ADRESSES, NB_AXES, pos)) {
        double angle[3], p[3];
        for (size_t a = 0; a < NB_AXES; a++) {
            journal("   Axe %u : %ld pas = %+.2f deg", (unsigned)(a + 1), (long)pos[a], angleDe(a, pos[a]));
        }
        for (int b = 0; b < 3; b++) {
            angle[b] = angleDe(b, pos[b]);
        }
        if (directe(angle, p)) {
            journal("   Bride : x %.1f  y %.1f  z %.1f mm", p[0], p[1], p[2]);
        }
    }
}

/* Position des bras à cet instant : pas des variateurs et angles (degrés). Lecture seule.
   false si un variateur ne répond pas (raison dans erreurBus()). */
bool lireBras(int32_t pos[NB_AXES], double angle[NB_AXES])
{
    for (size_t a = 0; a < NB_AXES; a++) {
        if (pasParTour[a] <= 0 && !bus.lireImpulsionsParTour(ADRESSES[a], pasParTour[a])) {
            pasParTour[a] = 0;
            return false;
        }
    }
    if (!bus.lirePositions(ADRESSES, NB_AXES, pos)) {
        return false;
    }
    for (size_t a = 0; a < NB_AXES; a++) {
        angle[a] = angleDe(a, pos[a]);
    }
    return true;
}

/* θ4 pour GETPOSITION et pos : lu dans le servo ; servo absent ou muet : la dernière consigne */
double theta4Actuel()
{
    double deg;
    uint32_t position;
    if (axe4.coupe && axe4Dxl.lire(DXL::POSITION, 4, position)) {
        calerTourAxe4(position, axe4.consigneDeg);   // libre : tourné à la main ou rallumé, au plus près
                                                     // de la dernière position connue
        return axe4.consigneDeg = degAxe4(position);
    }
    if (!axe4.actif) {
        axe4Pret();                             // branché ou rallumé depuis le démarrage ?
    }
    if (lireAxe4(deg)) {
        return deg;
    }
    journal("   Axe 4 : position illisible (%s), derniere consigne donnee", axe4.pret ? axe4Dxl.erreur() : axe4.raison);
    return axe4.consigneDeg;
}

/* GETPOSITION : position de la bride et θ4 à cet instant, pour getposition() du Raspberry */
void commandeGetPosition(Source source)
{
    journal("%s -> Teensy : GETPOSITION", nomSource(source));
    char message[192];
    int32_t pos[NB_AXES];
    double angle[3], p[3];
    if (!lireBras(pos, angle)) {
        snprintf(message, sizeof(message), "ERROR_GETPOSITION : %s", erreurBus());
    } else if (!directe(angle, p)) {
        snprintf(message, sizeof(message), "ERROR_GETPOSITION (configuration impossible : %.2f %.2f %.2f deg)", angle[0],
                 angle[1], angle[2]);
    } else {
        snprintf(message, sizeof(message), "POSITION %.3f %.3f %.3f %.3f", p[0], p[1], p[2], theta4Actuel());
    }
    repondre(source, message);
}

/* Angles des bras, pas des variateurs et position de la bride, sur une ligne du PC.
   false si un variateur ne répond pas. */
bool afficherPose()
{
    int32_t pos[NB_AXES];
    double angle[3], p[3];
    if (!lireBras(pos, angle)) {
        journal("POS : lecture impossible (%s)", erreurBus());
        return false;
    }
    double deg4;
    const bool axe4Lu = lireAxe4(deg4);
    char bride[192];
    if (directe(angle, p)) {
        int n = snprintf(bride, sizeof(bride), "x %+6.1f  y %+6.1f  z %+6.1f mm", p[0], p[1], p[2]);
        if (outilActif && axe4Lu) {
            pointeOutil(p, deg4, p);            // le repère utilisateur porte alors sur la pointe
            n += snprintf(bride + n, sizeof(bride) - n, " | pointe x %+6.1f  y %+6.1f  z %+6.1f mm", p[0], p[1], p[2]);
        }
        if (repereUtilisateurActif) {
            double u[3];
            versRepereUtilisateur(p, u);
            snprintf(bride + n, sizeof(bride) - n, " | utilisateur x %+6.1f  y %+6.1f  z %+6.1f mm", u[0], u[1], u[2]);
        }
    } else {
        snprintf(bride, sizeof(bride), "configuration impossible (zero ?)");
    }
    char axe4Texte[32] = " | axe 4 ?";
    if (axe4Lu) {
        snprintf(axe4Texte, sizeof(axe4Texte), " | axe 4 %+7.2f deg", deg4);
    }
    journal("POS  bras %+7.2f %+7.2f %+7.2f deg | %6ld %6ld %6ld pas | bride %s%s%s", angle[0], angle[1], angle[2],
            (long)pos[0], (long)pos[1], (long)pos[2], bride, axe4Texte, enMouvement() ? " | en mouvement" : "");
    return true;
}

/* Commande live du PC : "live" (marche/arrêt) ou "live 100" (marche, toutes les 100 ms) */
void commandeLive(const char *texte)
{
    const char *suite = texte + 4;
    while (*suite == ' ') {
        suite++;
    }
    if (*suite == '\0') {
        affichageContinu = !affichageContinu;
        periodeLiveMs = PERIODE_LIVE_MS;
    } else {
        char *fin;
        const long periode = strtol(suite, &fin, 10);
        if (fin == suite || *fin != '\0' || periode < 50 || periode > 5000) {
            journal("live : periode en ms entre 50 et 5000 (ex. live 100), ou live seul");
            return;
        }
        affichageContinu = true;
        periodeLiveMs = (uint32_t)periode;
    }
    if (affichageContinu) {
        journal("Affichage en continu toutes les %lu ms (live pour arreter)", (unsigned long)periodeLiveMs);
        prochainAffichageMs = millis();
    } else {
        journal("Affichage en continu arrete");
    }
}

/* Commande arret du PC : mouvement arrêté, file vidée, moteurs SOUS COUPLE (bras tenus) */
void arreterDepuisPC()
{
    if (!enMouvement() && fileTaille == 0) {
        journal("arret : aucun mouvement en cours");
        return;
    }
    if (brasEnMouvement() && !bus.arreterMouvement(suivi)) {
        journal("arret : %s", erreurBus());
        dernierControleMs = 0;                  // contrôle des variateurs tout de suite
    }
    arreterAxe4();
    viderFile();
    finAnnoncee = true;
    signalerErreur("mouvement arrete depuis le PC");
    journal("ARRETE depuis le PC : moteurs sous couple, bras tenus");
    afficherPose();
}

/* Commande regl du PC : réglages d'asservissement des variateurs côte à côte (LECTURE SEULE,
   rien n'est écrit). Valeurs brutes, comme au panneau ; <-- DIFFERENT : pas la même valeur
   partout. Pas pendant un mouvement : 48 lectures Modbus retarderaient son suivi. */
void afficherReglages()
{
    if (enMouvement()) {
        journal("regl : attendre la fin du mouvement");
        return;
    }
    struct Parametre {
        uint16_t registre;
        const char *nom;
        const char *role;
    };
    static const Parametre PARAMETRES[] = {
        {0x0004, "C00.04", "auto-reglage (0 manuel, 1 standard, 2 positionnement)"},
        {0x0005, "C00.05", "rigidite (1 a 31, defaut 12)"},
        {0x0006, "C00.06", "rapport d'inertie (%, 3000 = 30 fois le moteur)"},
        {0x0100, "C01.00", "gain de position 1 (0,1 rad/s, defaut 400)"},
        {0x0101, "C01.01", "gain de vitesse 1 (0,1 Hz, defaut 250)"},
        {0x0102, "C01.02", "integrale de vitesse 1 (0,01 ms, defaut 3184)"},
        {0x0103, "C01.03", "filtre de couple 1 (Hz, defaut 200)"},
        {0x0130, "C01.30", "notch adaptatif (0 non, 1 un, 2 deux, 3 remise a 0, 4 mesure seule)"},
        {0x0132, "C01.32", "frequence de resonance mesuree (Hz)"},
        {0x0133, "C01.33", "amplitude de la resonance mesuree (0,1 %)"},
        {0x0140, "C01.40", "notch 1 : frequence (Hz, 8000 = inactif)"},
        {0x0143, "C01.43", "notch 2 : frequence (Hz, 8000 = inactif)"},
        {0x0108, "C01.08", "gain de position 2 (0,1 rad/s)"},
        {0x0109, "C01.09", "gain de vitesse 2 (0,1 Hz)"},
        {0x0138, "C01.38", "mode de commutation de gains (defaut 0)"},
        {0x0113, "C01.13", "anticipation de vitesse : source (0 = aucune)"},
        {0x0114, "C01.14", "anticipation de vitesse (0,1 %)"},
        {0x0120, "C01.20", "filtre de consigne, moyenne A (0,1 ms, defaut 0)"},
        {0x0121, "C01.21", "filtre de consigne, moyenne B (0,1 ms, defaut 0)"},
        {0x0122, "C01.22", "filtre de consigne, passe-bas A (0,1 ms, defaut 0)"},
        {0x0123, "C01.23", "filtre de consigne, passe-bas B (0,1 ms, defaut 0)"},
        {0x1100, "C11.00", "mode des segments (4 enchaines, 0 avec attente)"},
    };
    char ligne[200];
    size_t n = snprintf(ligne, sizeof(ligne), "REGL   Param.");
    for (size_t a = 0; a < NB_AXES; a++) {
        n += snprintf(ligne + n, sizeof(ligne) - n, "      M%u", ADRESSES[a]);
    }
    journal("%s", ligne);
    for (const Parametre &p : PARAMETRES) {
        uint16_t valeur[NB_AXES];
        bool lu[NB_AXES];
        bool different = false;
        n = snprintf(ligne, sizeof(ligne), "REGL   %s", p.nom);
        for (size_t a = 0; a < NB_AXES; a++) {
            lu[a] = bus.lireParametre(ADRESSES[a], p.registre, valeur[a]);
            n += lu[a] ? snprintf(ligne + n, sizeof(ligne) - n, "  %6u", valeur[a])
                       : snprintf(ligne + n, sizeof(ligne) - n, "       ?");
            if (a > 0 && (lu[a] != lu[0] || (lu[a] && valeur[a] != valeur[0]))) {
                different = true;
            }
        }
        snprintf(ligne + n, sizeof(ligne) - n, "   %s%s", p.role, different ? "   <-- DIFFERENT" : "");
        journal("%s", ligne);
    }
    journal("REGL   (? = lecture refusee ou pas de reponse ; rien n'a ete modifie)");
}

/* Commande off du PC, 1re étape : rien n'est coupé, confirmation demandée */
void demanderOff()
{
    offEnAttente = true;
    offDemandeMs = millis();
    journal("ATTENTION : off COUPE LE COUPLE des %u moteurs : LES BRAS VONT RETOMBER.", (unsigned)NB_AXES);
    journal("Tenir les bras (ou les poser au repos), puis tapez oui dans les %lu s. Toute autre ligne annule.",
            (unsigned long)(CONFIRMATION_OFF_MS / 1000));
}

/* S-OFF de tous les moteurs. Le robot reste hors couple, sans remise automatique */
void couperCouple(const char *pourquoi, bool parArret)
{
    finAnnoncee = true;
    arretDemande = false;
    coupleCoupe = true;
    coupeParArret = parArret;
    etat = EtatRobot::DEFAUT;
    snprintf(raison, sizeof(raison), "%s", pourquoi);
    if (bus.couperTous(ADRESSES, NB_AXES)) {
        journal("COUPLE COUPE : moteurs libres. Pour les remettre sous couple : on%s.",
                parArret ? ", ou start() du Raspberry" : "");
    } else {
        journal("COUPURE INCOMPLETE : %s", erreurBus());
    }
}

/* off confirmé : mouvement arrêté, file vidée, couple coupé jusqu'à la commande on */
void couperDepuisPC()
{
    if (enMouvement() || fileTaille > 0) {
        if (brasEnMouvement()) {
            bus.arreterMouvement(suivi);
        }
        arreterAxe4();                          // le servo de rotation reste sous couple
        signalerErreur("mouvement arrete : couple coupe depuis le PC");
    }
    viderFile();
    couperCouple("couple coupe depuis le PC (commande on pour le remettre)", false);
}

/* WAIT_MOTION : la réponse part de repondreFinMouvements(), quand tout est fini */
void commandeWaitMotion(Source source)
{
    journal("%s -> Teensy : WAIT_MOTION", nomSource(source));
    attenteFin = true;
    attenteFinSource = source;
}

void repondreFinMouvements()
{
    if (!attenteFin || (etat == EtatRobot::PRET && (enMouvement() || fileTaille > 0))) {
        return;
    }
    attenteFin = false;
    char message[192];
    if (erreurASignaler[0] != '\0') {
        snprintf(message, sizeof(message), "ERROR MOUVEMENT PRECEDENT : %s", erreurASignaler);
        erreurASignaler[0] = '\0';
        repondre(attenteFinSource, message);
    } else if (etat != EtatRobot::PRET) {
        snprintf(message, sizeof(message), "ERROR ROBOT PAS PRET : %s", raison);
        repondre(attenteFinSource, message);
    } else {
        repondre(attenteFinSource, "MOTION_DONE");
    }
}

/* STOP_AFTER_MOVE : coupure du couple demandée pour la fin des mouvements (voir loop). Refusée si
   le dernier mouvement a échoué ou si le plateau devait s'arrêter plus haut que ARRET_Z_MAX_MM. */
void commandeStopAfterMove(Source source)
{
    journal("%s -> Teensy : STOP_AFTER_MOVE", nomSource(source));
    char message[192];
    int32_t fin[NB_AXES];
    double angle[3], p[3];
    if (etat != EtatRobot::PRET) {
        snprintf(message, sizeof(message), "ERROR ROBOT PAS PRET : %s", raison);
    } else if (erreurASignaler[0] != '\0') {
        snprintf(message, sizeof(message), "ERROR MOUVEMENT PRECEDENT : %s", erreurASignaler);
        erreurASignaler[0] = '\0';
    } else if (!departAttendu(fin)) {
        snprintf(message, sizeof(message), "ERROR_LECTURE_POSITIONS : %s", erreurBus());
    } else {
        for (int b = 0; b < 3; b++) {
            angle[b] = angleDe(b, fin[b]);
        }
        if (!directe(angle, p) || p[2] > ARRET_Z_MAX_MM) {
            snprintf(message, sizeof(message),
                     "ERROR_STOP_AFTER_MOVE (plateau trop haut pour couper les moteurs : z doit etre sous %.0f mm)",
                     ARRET_Z_MAX_MM);
        } else {
            arretDemande = true;
            snprintf(message, sizeof(message), "STOP_QUEUED");
        }
    }
    repondre(source, message);
}

/* Remise sous couple sur place (les moteurs tiennent les bras là où ils sont) : commande on du PC,
   après off ou pour réessayer tout de suite après un défaut ; HOMING après STOP_AFTER_MOVE */
void remettreCouple()
{
    coupleCoupe = false;
    if (etat == EtatRobot::PRET) {
        journal("Moteurs deja sous couple");
        return;
    }
    journal("Remise sous couple : les moteurs tiennent les bras la ou ils sont");
    derniereRepriseMs = millis();
    essayerReprise();
    if (etat != EtatRobot::PRET) {
        journal("Remise sous couple impossible pour l'instant : %s", raison);
    }
}

void traiterLigne(Source source, char *texte)
{
    while (*texte == ' ' || *texte == '\t') {
        texte++;
    }
    size_t longueur = strlen(texte);
    while (longueur > 0 && (texte[longueur - 1] == ' ' || texte[longueur - 1] == '\t')) {
        texte[--longueur] = '\0';
    }
    /* Console série du Raspberry active : son invite peut précéder une commande */
    if (strstr(texte, "login:") != nullptr) {
        journal("ATTENTION : console serie du Raspberry active (raspi-config > Serial Port > login shell : No)");
        texte = strrchr(texte, ':') + 1;
        while (*texte == ' ') {
            texte++;
        }
    }
    if (*texte == '\0') {
        if (source == Source::PC) {
            afficherEtat();
        }
        return;
    }

    /* off en attente de confirmation : oui dans le délai coupe, toute autre ligne du PC annule */
    if (source == Source::PC && offEnAttente) {
        offEnAttente = false;
        if (strcasecmp(texte, "oui") == 0) {
            if (millis() - offDemandeMs <= CONFIRMATION_OFF_MS) {
                couperDepuisPC();
            } else {
                journal("off : confirmation trop tardive, rien n'est coupe. Retapez off.");
            }
            return;
        }
        journal("off annule : rien n'est coupe");
    }

    if (rx.active && source == rx.source) {
        rx.derniereLigneMs = millis();
        if (strcmp(texte, "END_MATRIX") == 0) {
            terminerMatrice(source);
        } else if (strcmp(texte, "STOP") == 0) {
            rx.active = false;
            journal("%s -> Teensy : STOP (matrice abandonnee)", nomSource(source));
            repondre(source, "STOPPED");
        } else {
            ajouterPoint(texte);
        }
        return;
    }

    /* Nouvelle commande de celui qui attendait MOTION_DONE : il n'attend plus, ne pas mélanger les
       réponses (une ligne parasite, elle, ne change rien : voir la fin) */
    const bool attendait = attenteFin && source == attenteFinSource;
    if (attendait) {
        attenteFin = false;
    }
    const bool pinceAttendait = pince.attendReponse && source == pince.source;
    if (pinceAttendait) {
        pince.attendReponse = false;            // la pince finit son mouvement, sans réponse
    }

    if (strcmp(texte, "PING") == 0) {
        journal("%s -> Teensy : PING", nomSource(source));
        char message[192];
        if (etat != EtatRobot::PRET) {
            snprintf(message, sizeof(message), "ERROR ROBOT PAS PRET : %s", raison);
            repondre(source, message);
        } else if (erreurASignaler[0] != '\0') {
            snprintf(message, sizeof(message), "ERROR MOUVEMENT PRECEDENT : %s", erreurASignaler);
            erreurASignaler[0] = '\0';
            repondre(source, message);
        } else {
            repondre(source, "OK PRET POUR COMMUNICATION");
        }
    } else if (strncmp(texte, "TYPE ", 5) == 0) {
        typeEnAttente = true;
        if (strcmp(texte + 5, "JOINT") == 0) {
            typeRecu = TypeMouvement::JOINT;
        } else if (strcmp(texte + 5, "LINEAIRE") == 0) {
            typeRecu = TypeMouvement::LINEAIRE;
        } else {
            typeEnAttente = false;
            journal("%s -> Teensy : %s (type inconnu, ignore)", nomSource(source), texte);
        }
    } else if (strcmp(texte, "START_MATRIX") == 0) {
        commencerMatrice(source);
    } else if (strcmp(texte, "STOP") == 0) {
        /* Fin de communication : le mouvement en cours et la file CONTINUENT */
        typeEnAttente = false;
        journal("%s -> Teensy : STOP (fin de communication, le robot continue)", nomSource(source));
        repondre(source, "STOPPED");
    } else if (strncmp(texte, "SERVO_OFF ", 10) == 0 || strncmp(texte, "SERVO_ON ", 9) == 0) {
        commandeServos(source, texte);
    } else if (strncmp(texte, "OPEN ", 5) == 0 || strncmp(texte, "CLOSE ", 6) == 0) {
        journal("%s -> Teensy : %s", nomSource(source), texte);
        commandePince(source, texte);
    } else if (strcmp(texte, "HOMING") == 0 || (source == Source::PC && strcasecmp(texte, "homing") == 0)) {
        lancerHoming(source);
    } else if ((source == Source::PC ? strncasecmp(texte, "SET_HOMING", 10) : strncmp(texte, "SET_HOMING", 10)) == 0
               && (texte[10] == ' ' || texte[10] == '\0')) {
        commandeSetHoming(source, texte + 10);
    } else if (strcmp(texte, "GETPOSITION") == 0) {
        commandeGetPosition(source);
    } else if (strncmp(texte, "SET_FRAME", 9) == 0 && (texte[9] == ' ' || texte[9] == '\0')) {
        commandeSetFrame(source, texte + 9);
    } else if (strncmp(texte, "USE_FRAME ", 10) == 0) {
        commandeUseFrame(source, texte + 10);
    } else if (strcmp(texte, "GET_FRAME") == 0) {
        commandeGetFrame(source);
    } else if (strncmp(texte, "SET_TOOL", 8) == 0 && (texte[8] == ' ' || texte[8] == '\0')) {
        commandeSetTool(source, texte + 8);
    } else if (strncmp(texte, "USE_TOOL ", 9) == 0) {
        commandeUseTool(source, texte + 9);
    } else if (strcmp(texte, "GET_TOOL") == 0) {
        commandeGetTool(source);
    } else if (strcmp(texte, "WAIT_MOTION") == 0) {
        commandeWaitMotion(source);
    } else if (strcmp(texte, "STOP_AFTER_MOVE") == 0) {
        commandeStopAfterMove(source);
    } else if (source == Source::PC && strcmp(texte, "?") == 0) {
        afficherEtat();
    } else if (source == Source::PC && strcasecmp(texte, "pos") == 0) {
        afficherPose();
    } else if (source == Source::PC && strncasecmp(texte, "live", 4) == 0 && (texte[4] == '\0' || texte[4] == ' ')) {
        commandeLive(texte);
    } else if (source == Source::PC && strcasecmp(texte, "arret") == 0) {
        arreterDepuisPC();
    } else if (source == Source::PC && strcasecmp(texte, "regl") == 0) {
        afficherReglages();
    } else if (source == Source::PC && strcasecmp(texte, "off") == 0) {
        demanderOff();
    } else if (source == Source::PC && strcasecmp(texte, "on") == 0) {
        remettreCouple();
    } else {
        attenteFin = attenteFin || attendait;
        pince.attendReponse = pince.attendReponse || pinceAttendait;
        journal("%s -> Teensy : \"%s\" (pas une commande : ignoree)", nomSource(source), texte);
    }
}

/* Lit tout ce qui est arrivé sur une liaison et traite chaque ligne complète */
void lireLiaison(Stream &liaison, LecteurLigne &l, Source source)
{
    while (liaison.available() > 0) {
        const int c = liaison.read();
        if (c == '\n' || c == '\r') {
            if (l.tropLongue) {
                journal("%s : ligne trop longue, ignoree", nomSource(source));
                if (rx.active && source == rx.source && rx.erreur[0] == '\0') {
                    snprintf(rx.erreur, sizeof(rx.erreur), "ERROR_LINE_TOO_LONG (point %u)", (unsigned)(rx.nbPoints + 1));
                }
            } else if (l.longueur > 0) {
                l.texte[l.longueur] = '\0';
                traiterLigne(source, l.texte);
            } else if (source == Source::PC && c == '\n') {
                afficherEtat();                 // Entrée seule dans le moniteur : état
            }
            l.longueur = 0;
            l.tropLongue = false;
        } else if (l.longueur < TAILLE_LIGNE - 1) {
            l.texte[l.longueur++] = (c >= ' ' && c <= '~') ? (char)c : '?';   // parasites remplacés
        } else {
            l.tropLongue = true;
        }
    }
}

/* ------------------------- Programme ------------------------- */

void afficherBanniere()
{
    journal("=== Robot delta : Raspberry sur Serial1, %u variateurs sur Serial2 (RS485) ===", (unsigned)NB_AXES);
    journal("Commandes du Raspberry aussi acceptees ici ; Entree ou ? : etat du robot.");
    journal("PC : homing | set_homing x y z 0 | pos | live (position en continu) | live 100 | arret | regl | off | on");
    afficherEtat();
}

void setup()
{
    Serial.begin(115200);                       // USB vers le PC (journal)
    raspberry.begin(DEBIT_PI);
    raspberry.addMemoryForRead(memoireReception, sizeof(memoireReception));
    bus.begin(DEBIT_VARIATEURS);                // rien n'est écrit dans les variateurs ici
    bus.vitesseLimiteRpm = VITESSE_LIMITE_RPM;
    bus.toleranceArrivee = TOLERANCE_ARRIVEE_PAS;
    bus.delaiArriveeMs = DELAI_ARRIVEE_MS;
    bus.attenteEntreSegments = ATTENTE_ENTRE_SEGMENTS;
    const uint32_t debut = millis();
    while (!Serial && millis() - debut < 1000) {   // le PC est facultatif : 1 s au plus
    }
    essayerReprise();                           // moteurs déjà sous couple : rien n'est coupé
    pinceDxl.begin(PINCE_DEBIT);
    if (!preparerPince()) {
        journal("Pince pas prete : %s (nouvel essai a chaque OPEN / CLOSE)", pince.raison);
    }
    axe4Dxl.begin(AXE4_DEBIT);
    if (!preparerAxe4()) {
        journal("Axe 4 pas pret : %s (nouvel essai au HOMING et aux mouvements qui tournent)", axe4.raison);
    }
    derniereRepriseMs = millis();
}

void loop()
{
    const bool pc = (bool)Serial;
    if (pc && !pcConnecte) {
        affichageContinu = false;               // moniteur rouvert : pas de défilement surprise
        afficherBanniere();
    }
    pcConnecte = pc;

    lireLiaison(raspberry, lignePi, Source::RASPBERRY);
    lireLiaison(Serial, lignePC, Source::PC);

    const uint32_t maintenant = millis();
    if (etat == EtatRobot::PRET) {
        /* Mouvement en cours : suivi sans bloquer (les commandes restent lues) */
        if (brasEnMouvement() && bus.suivreMouvement(suivi) == EtatMouvement::ERREUR) {
            char message[160];
            snprintf(message, sizeof(message), "mouvement interrompu : %s", erreurBus());
            signalerErreur(message);
            arreterAxe4();
            viderFile();
            finAnnoncee = true;
            dernierControleMs = 0;              // contrôle des variateurs tout de suite
        }
        suivreAxe4();
        if (!finAnnoncee && suivi.etat == EtatMouvement::TERMINE) {
            finAnnoncee = true;
            journal("   Mouvement termine (prevu %.0f ms ; arrivees : %.0f %.0f %.0f ms)", suivi.dureePrevueMs,
                    suivi.arriveeMs[0], suivi.arriveeMs[1], suivi.arriveeMs[2]);
        }
        /* Contrôle des variateurs */
        const uint32_t periode = brasEnMouvement() ? CONTROLE_MOUVEMENT_MS : CONTROLE_REPOS_MS;
        if (dernierControleMs == 0 || millis() - dernierControleMs >= periode) {
            dernierControleMs = millis();
            char message[128];
            if (!controlerVariateurs(message, sizeof(message))) {
                passerEnDefaut(message);
            }
        }
        /* Mouvement suivant de la file */
        if (etat == EtatRobot::PRET && !enMouvement() && fileTaille > 0) {
            lancerSuivant();
        }
        /* STOP_AFTER_MOVE : tous les mouvements sont allés au bout, le plateau est en bas */
        if (arretDemande && etat == EtatRobot::PRET && !enMouvement() && fileTaille == 0) {
            repondreFinMouvements();            // WAIT_MOTION éventuel : avant de quitter PRET
            couperCouple("moteurs coupes par stop() : start() pour repartir", true);
            char sansReponse[192];
            couperServos(true, true, "stop()", sansReponse, sizeof(sansReponse));   // pince et axe 4 aussi
        }
    } else if (!coupleCoupe && maintenant - derniereRepriseMs >= REPRISE_MS) {   // coupé exprès : attendre on ou HOMING
        derniereRepriseMs = maintenant;
        essayerReprise();
    }
    repondreFinMouvements();
    suivrePince();

    /* Affichage en continu sur le PC (commande live) ; variateur muet : un essai toutes les 2 s */
    if (affichageContinu && pc && (int32_t)(millis() - prochainAffichageMs) >= 0) {
        prochainAffichageMs = millis() + (afficherPose() ? periodeLiveMs : 2000);
    }

    /* Raspberry muet en pleine matrice (éteint, câble) : matrice abandonnée */
    if (rx.active && millis() - rx.derniereLigneMs > MATRICE_SILENCE_MS) {
        rx.active = false;
        journal("Matrice abandonnee : plus rien recu depuis %lu ms (%u points)", (unsigned long)MATRICE_SILENCE_MS,
                (unsigned)rx.nbPoints);
    }
}
