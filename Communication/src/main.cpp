/*
 * main.cpp : programme du robot delta, sur le Teensy 4.1
 *
 * Le Raspberry Pi (Communication/fonctionrasp.py) calcule les trajectoires et les envoie par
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
 *                         horizontal, θ > 0 vers le bas), duree_ms = pas de temps (le même partout)
 *   END_MATRIX            -> MATRIX_DONE : mouvement lancé, ou mis en file si un autre est en cours
 *                            ERROR_... : refusé, la raison est dans le message
 *   STOP                  -> STOPPED : FIN DE COMMUNICATION seulement (fonctionrasp.py l'envoie
 *                            juste après MATRIX_DONE) : le robot CONTINUE son mouvement
 *   OPEN n | CLOSE n      -> OK OPEN n | OK CLOSE n (pince : voir commanderPince)
 *   autre ligne           (rien) : ignorée (ex. invite "login:" de la console du Raspberry)
 *
 * Sécurités : le robot ne lâche jamais ses bras.
 *   - Le couple n'est JAMAIS coupé par ce programme : un arrêt relâche seulement DI6, les
 *     moteurs tiennent leur position.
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
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================ RÉGLAGES ============================ */

/* Axes 1 à 3 = bras, variateurs A6-RS (bus RS485, bibliothèque A6RS). Le 4e axe (rotation
   du plateau) et la pince sont des servos DYNAMIXEL XC330-M181-T : autre bus (TTL demi-duplex),
   autre protocole (Dynamixel 2.0), 4096 pas par tour. Ils ne sont pas encore pilotés : la 4e
   colonne de la matrice (θ4) est ignorée, et OPEN/CLOSE ne bougent rien. */
constexpr size_t NB_AXES = 3;
const uint8_t ADRESSES[NB_AXES] = {1, 2, 3};                     // C0A.00 de chaque variateur
const int32_t ZERO_PAS[NB_AXES] = {5000, 5000, 5000};            // position à θ = 0 (bras horizontal)
const int8_t SENS[NB_AXES] = {1, 1, 1};                          // +1 : θ augmente avec la position
const double ANGLE_MIN_DEG[NB_AXES] = {-40.0, -40.0, -40.0};     // butées logicielles (à adapter)
const double ANGLE_MAX_DEG[NB_AXES] = {95.0, 95.0, 95.0};        // bras pendants au repos : 90°
constexpr double VITESSE_MAX_DEG_S = 90.0;      // vitesse max d'un axe dans une matrice (= 15 tr/min)
constexpr uint16_t VITESSE_LIMITE_RPM = 15;     // la même limite, pour la bibliothèque
constexpr double ERREUR_LIGNE_MAX_DEG = 2.0;    // ligne refusée si un moteur s'écarte de plus de 2°
                                                // (environ 7 mm au bout d'un bras) de sa trajectoire :
                                                // le variateur n'accepte que des tr/min ENTIERS
                                                // (1 tr/min = 6°/s), les moteurs lents vont trop vite

/* Cadre de travail de la bride (mm, repère de la base), comme trajectoires4Axes.py */
const double CADRE_MIN_MM[3] = {-150.0, -150.0, -530.0};
const double CADRE_MAX_MM[3] = {150.0, 150.0, -230.0};

/* Géométrie du robot (mm), comme Coords/DeltaCoord_fixed (1).py */
constexpr double W_BASE = 100.0;
constexpr double R_PLAT = 40.0;
constexpr double W_PLAT = 20.0;
constexpr double L_BRAS = 200.0;
constexpr double L_BARRE = 430.0;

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

A6RSMouvement file[FILE_MAX];                   // mouvements reçus pendant un autre
size_t fileDebut = 0;
size_t fileTaille = 0;

enum class Source : uint8_t { RASPBERRY, PC };

/* Matrice en cours de réception, en impulsions : positions[p * NB_AXES + axe] */
DMAMEM int32_t positions[MAX_POINTS * NB_AXES];
struct Reception {
    bool active = false;
    Source source = Source::RASPBERRY;
    bool typeConnu = false;
    TypeMouvement type = TypeMouvement::JOINT;
    size_t nbPoints = 0;
    int32_t pasMs = 0;
    char erreur[128] = "";                      // première erreur ("" : aucune)
    uint32_t derniereLigneMs = 0;
    bool axe4Ignore = false;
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

bool dansCadre(const double p[3])
{
    for (int k = 0; k < 3; k++) {
        if (p[k] < CADRE_MIN_MM[k] - 1e-6 || p[k] > CADRE_MAX_MM[k] + 1e-6) {
            return false;
        }
    }
    return true;
}

double angleDe(size_t axe, int32_t pas)
{
    return A6RSPlanif::angleDepuisImpulsions(pas, ZERO_PAS[axe], SENS[axe], pasParTour[axe]);
}

/* ------------------------- État du robot ------------------------- */

bool enMouvement()
{
    return suivi.etat == EtatMouvement::EN_COURS || suivi.etat == EtatMouvement::FINITION;
}

void viderFile()
{
    fileDebut = 0;
    fileTaille = 0;
}

/* Échec d'un mouvement : dit au Raspberry au prochain PING (il ne lit rien entre deux envois) */
void signalerErreur(const char *message)
{
    versAscii(message, erreurASignaler, sizeof(erreurASignaler));
    journal("ERREUR : %s (sera dite au prochain PING)", erreurASignaler);
}

/* Défaut : mouvement arrêté (DI6 relâchée), file vidée, moteurs JAMAIS coupés */
void passerEnDefaut(const char *message)
{
    if (enMouvement()) {
        bus.arreterMouvement(suivi);
    }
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
    if (!bus.preparerRobot(ADRESSES, NB_AXES)) {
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

bool ajouterAFile(const A6RSMouvement &m)
{
    if (fileTaille >= FILE_MAX) {
        return false;
    }
    file[(fileDebut + fileTaille) % FILE_MAX] = m;
    fileTaille++;
    return true;
}

void lancerSuivant()
{
    const A6RSMouvement m = file[fileDebut];
    fileDebut = (fileDebut + 1) % FILE_MAX;
    fileTaille--;
    if (!bus.lancerMouvement(ADRESSES, NB_AXES, m, suivi)) {
        char message[160];
        snprintf(message, sizeof(message), "mouvement en file pas lance : %s", erreurBus());
        signalerErreur(message);
        viderFile();
        dernierControleMs = 0;                  // contrôle des variateurs tout de suite
        return;
    }
    finAnnoncee = false;
    journal("Depart du mouvement %s en file (%.0f ms), %u encore en attente", nomType(m.type), m.dureeMs,
            (unsigned)fileTaille);
}

/* Position de départ attendue pour une nouvelle matrice : fin du dernier mouvement en file,
   sinon fin du mouvement en cours, sinon position actuelle */
bool departAttendu(int32_t depart[])
{
    if (fileTaille > 0) {
        const A6RSMouvement &dernier = file[(fileDebut + fileTaille - 1) % FILE_MAX];
        memcpy(depart, dernier.cibles, NB_AXES * sizeof(int32_t));
        return true;
    }
    if (enMouvement()) {
        memcpy(depart, suivi.cibles, NB_AXES * sizeof(int32_t));
        return true;
    }
    return bus.lirePositions(ADRESSES, NB_AXES, depart);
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
    if (v[3] != 0) {
        rx.axe4Ignore = true;                   // θ4 : servo Dynamixel, pas encore piloté
    }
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
        }
    }
    return true;
}

void terminerMatrice(Source source)
{
    rx.active = false;
    journal("%s -> Teensy : END_MATRIX (%u points, pas %ld ms)", nomSource(source), (unsigned)rx.nbPoints,
            (long)rx.pasMs);
    char message[192];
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
    if (etat != EtatRobot::PRET) {
        snprintf(message, sizeof(message), "ERROR_ROBOT_PAS_PRET : %s", raison);
        repondre(source, message);
        return;
    }
    if (!verifierTrajectoire(message, sizeof(message))) {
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
    A6RSMouvement m;
    if (!A6RSPlanif::preparerMouvement(rx.type, positions, rx.nbPoints, NB_AXES, rx.pasMs, pasParTour,
                                       VITESSE_LIMITE_RPM, m)) {
        repondre(source, "ERROR_TRAJECTOIRE_TROP_COURTE (16 ms au moins)");
        return;
    }
    if (rx.type == TypeMouvement::LINEAIRE && m.ecartMaxMs < 0.0) {
        snprintf(message, sizeof(message), "ERROR_VITESSE (un segment depasse %u tr/min)", VITESSE_LIMITE_RPM);
        repondre(source, message);
        return;
    }
    if (rx.type == TypeMouvement::LINEAIRE && m.erreurMaxDeg > ERREUR_LIGNE_MAX_DEG) {
        snprintf(message, sizeof(message),
                 "ERROR_LIGNE_IMPRECISE (un moteur s'ecarterait de %.1f deg > %.1f : bras trop lents pour les "
                 "tr/min entiers du variateur, augmenter la vitesse ou faire un mouvement JOINT)",
                 m.erreurMaxDeg, ERREUR_LIGNE_MAX_DEG);
        repondre(source, message);
        return;
    }
    if (rx.type == TypeMouvement::LINEAIRE) {
        journal("   Ligne : ecart max d'un moteur %.2f deg (tr/min entiers)", m.erreurMaxDeg);
    }
    if (rx.axe4Ignore) {
        journal("   (axe 4 = servo Dynamixel, pas encore pilote : colonne 4 ignoree)");
    }
    if (!enMouvement() && fileTaille == 0) {
        if (!bus.lancerMouvement(ADRESSES, NB_AXES, m, suivi)) {
            char texte[128];
            versAscii(erreurBus(), texte, sizeof(texte));
            snprintf(message, sizeof(message), "ERROR_LANCEMENT : %s", texte);
            repondre(source, message);
            dernierControleMs = 0;              // contrôle des variateurs tout de suite
            return;
        }
        finAnnoncee = false;
        repondre(source, "MATRIX_DONE");
        journal("   Mouvement %s lance : %u points, %.0f ms", nomType(m.type), (unsigned)rx.nbPoints, m.dureeMs);
        return;
    }
    if (!ajouterAFile(m)) {
        repondre(source, "ERROR_FILE_PLEINE (attendre la fin des mouvements en cours)");
        return;
    }
    repondre(source, "MATRIX_DONE");
    journal("   Mouvement %s mis en file (%u en attente)", nomType(m.type), (unsigned)fileTaille);
}

/* ------------------------- Pince ------------------------- */

/* La pince est un servo Dynamixel XC330 (bus TTL, protocole 2.0) : pas encore piloté, rien ne bouge */
bool commanderPince(bool ouvrir, long pourcentage)
{
    journal("   Pince : %s %ld %% (servo Dynamixel pas encore pilote : rien ne bouge)", ouvrir ? "OPEN" : "CLOSE",
            pourcentage);
    return true;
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
    char reponse[64];
    if (fin == nombre || *fin != '\0' || errno == ERANGE || pourcentage < 0 || pourcentage > 100) {
        snprintf(reponse, sizeof(reponse), "ERROR %s : POURCENTAGE ENTRE 0 ET 100 ATTENDU", action);
    } else if (!commanderPince(ouvrir, pourcentage)) {
        snprintf(reponse, sizeof(reponse), "ERROR %s : PINCE EN ERREUR", action);
    } else {
        snprintf(reponse, sizeof(reponse), "OK %s %ld", action, pourcentage);
    }
    repondre(source, reponse);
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
    } else if (strncmp(texte, "OPEN ", 5) == 0 || strncmp(texte, "CLOSE ", 6) == 0) {
        journal("%s -> Teensy : %s", nomSource(source), texte);
        commandePince(source, texte);
    } else if (source == Source::PC && strcmp(texte, "?") == 0) {
        afficherEtat();
    } else {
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
    afficherEtat();
}

void setup()
{
    Serial.begin(115200);                       // USB vers le PC (journal)
    raspberry.begin(DEBIT_PI);
    raspberry.addMemoryForRead(memoireReception, sizeof(memoireReception));
    bus.begin(DEBIT_VARIATEURS);                // rien n'est écrit dans les variateurs ici
    bus.vitesseLimiteRpm = VITESSE_LIMITE_RPM;
    const uint32_t debut = millis();
    while (!Serial && millis() - debut < 1000) {   // le PC est facultatif : 1 s au plus
    }
    essayerReprise();                           // moteurs déjà sous couple : rien n'est coupé
    derniereRepriseMs = millis();
}

void loop()
{
    const bool pc = (bool)Serial;
    if (pc && !pcConnecte) {
        afficherBanniere();
    }
    pcConnecte = pc;

    lireLiaison(raspberry, lignePi, Source::RASPBERRY);
    lireLiaison(Serial, lignePC, Source::PC);

    const uint32_t maintenant = millis();
    if (etat == EtatRobot::PRET) {
        /* Mouvement en cours : suivi sans bloquer (les commandes restent lues) */
        if (enMouvement() && bus.suivreMouvement(suivi) == EtatMouvement::ERREUR) {
            char message[160];
            snprintf(message, sizeof(message), "mouvement interrompu : %s", erreurBus());
            signalerErreur(message);
            viderFile();
            finAnnoncee = true;
            dernierControleMs = 0;              // contrôle des variateurs tout de suite
        }
        if (!finAnnoncee && suivi.etat == EtatMouvement::TERMINE) {
            finAnnoncee = true;
            journal("   Mouvement termine (prevu %.0f ms ; arrivees : %.0f %.0f %.0f ms)", suivi.dureePrevueMs,
                    suivi.arriveeMs[0], suivi.arriveeMs[1], suivi.arriveeMs[2]);
        }
        /* Contrôle des variateurs */
        const uint32_t periode = enMouvement() ? CONTROLE_MOUVEMENT_MS : CONTROLE_REPOS_MS;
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
    } else if (maintenant - derniereRepriseMs >= REPRISE_MS) {
        derniereRepriseMs = maintenant;
        essayerReprise();
    }

    /* Raspberry muet en pleine matrice (éteint, câble) : matrice abandonnée */
    if (rx.active && millis() - rx.derniereLigneMs > MATRICE_SILENCE_MS) {
        rx.active = false;
        journal("Matrice abandonnee : plus rien recu depuis %lu ms (%u points)", (unsigned long)MATRICE_SILENCE_MS,
                (unsigned)rx.nbPoints);
    }
}
