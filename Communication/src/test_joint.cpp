/*
 * test_joint.cpp
 *
 * Premier essai de la bibliothèque A6RS sur le robot : mouvement ARTICULAIRE des 3 bras
 * ensemble, de la position actuelle vers des angles moteurs donnés. Les 3 moteurs partent
 * et arrivent ensemble (un trapèze chacun, fait par le variateur dans le segment 1).
 *
 * Convention de DeltaCoord : θ = 0 bras horizontal, θ > 0 bras vers le bas.
 *   angle = SENS x (position - ZERO_PAS) x 360 / C00.02   (bras horizontal : 5000 pas)
 *
 * Commandes (moniteur série, puis Entrée) :
 *   on                 règle les variateurs et met les 3 moteurs sous couple : ils tiennent
 *                      leurs bras là où ils sont (rien n'est coupé s'ils l'étaient déjà)
 *   j 0 0 0            PRÉPARE un mouvement vers θ1 = θ2 = θ3 = 0° et affiche le plan
 *                      (durée, vitesses, position du plateau au départ et à l'arrivée)
 *   jp 5000 5000 5000  pareil, en pas du variateur
 *   go                 lance le mouvement préparé
 *   stop               arrête le mouvement : les moteurs RESTENT sous couple (bras tenus)
 *   regl               compare les réglages d'asservissement des 3 variateurs (lecture seule)
 *   set C01.00 200     écrit un réglage EN DIRECT sur les 3 variateurs (set C01.00 200 2 :
 *                      variateur 2 seul), puis le relit. Gains : au plus x2 par commande.
 *                      Avec C0A.05 = 0 (réglage du robot), c'est TEMPORAIRE : perdu à
 *                      l'extinction du variateur. Pour le garder : l'entrer au panneau.
 *   modifs             ce qui a été changé par set (avant -> maintenant) : à recopier au panneau
 *   retour             remet toutes les valeurs d'avant les set (ex. un moteur qui vibre)
 *   annule             remet seulement le paramètre du dernier set à sa valeur d'avant
 *   Après on, les bras au repos sont SURVEILLÉS : s'ils se mettent à osciller (de plus en
 *   plus), le dernier set est annulé tout seul, puis tous les set si ça continue.
 *   (Entrée)           angles, pas et position du plateau
 *   off                coupe le couple des 3 moteurs : LES BRAS RETOMBENT (les tenir)
 *
 * Sécurités :
 *   - rien ne bouge sans go, et go refuse si le robot a bougé depuis j ;
 *   - angles visés entre ANGLE_MIN_DEG et ANGLE_MAX_DEG ;
 *   - chemin vérifié point par point avec la cinématique de DeltaCoord : les barres doivent
 *     pouvoir se fermer sur le plateau (sinon : configuration impossible, refusée) ;
 *   - vitesse au plus VITESSE_MAX_DEG_S, accélération ACCEL_DEG_S2 ;
 *   - le couple n'est jamais coupé seul : stop, erreur ou retard arrêtent les moteurs
 *     sous couple ; seule la commande off le coupe.
 *
 * Câblage : le même que test_rs485 (broche 8 -> DI, broche 7 <- RO, broche 2 -> DE et RE).
 * Lancement : PlatformIO > PROJECT TASKS > test_joint > Upload and Monitor.
 */

#include <Arduino.h>
#include <A6RS.h>

/* ============================ RÉGLAGES ============================ */

const uint8_t MOTEURS[] = {1, 2, 3};          // adresses des variateurs des bras (C0A.00)
constexpr int32_t ZERO_PAS = 5000;            // position du bras horizontal (θ = 0)
constexpr int8_t SENS = 1;                    // +1 : θ augmente avec la position
constexpr double ANGLE_MIN_DEG = -40.0;       // butées logicielles des bras (à adapter)
constexpr double ANGLE_MAX_DEG = 90.0;
constexpr double VITESSE_MAX_DEG_S = 20.0;    // vitesse maximale d'un bras (20°/s = 3,3 tr/min)
constexpr double ACCEL_DEG_S2 = 40.0;         // accélération des bras
constexpr double DUREE_MIN_S = 0.5;           // durée minimale d'un mouvement
constexpr int32_t BOUGE_PAS = 20;             // go refusé si un bras a bougé de plus depuis j
constexpr int32_t TOLERANCE_PAS = 25;         // "arrivé" à moins de 25 pas (0,9°) de la cible
constexpr uint32_t DELAI_ARRIVEE_MS = 6000;   // laissé après la durée prévue (fin lente, réglage mou)

/* Géométrie du robot (mm), mesurée sur le robot le 09/12/2026, comme main.cpp et
   Coords/DeltaCoord_fixed (1).py */
constexpr double W_BASE = 200.0;              // centre du robot -> axe d'un moteur (perpendiculaire)
constexpr double R_PLAT = 50.0;               // centre du plateau -> axe des 2 rotules du bas d'une paire
constexpr double W_PLAT = R_PLAT / 2;
constexpr double L_BRAS = 200.0;              // axe du moteur -> axe des 2 rotules du haut
constexpr double L_BARRE = 450.0;             // centre à centre des rotules d'une barre

/* ================================================================== */

constexpr size_t NB = sizeof(MOTEURS);
static_assert(NB == 3, "la cinématique du delta suppose 3 bras");

A6RS bus(Serial2, 2);                         // RX2 = broche 7, TX2 = broche 8, DE/RE = broche 2
A6RSSuivi suivi;
int32_t pasParTour[NB] = {};
bool prevu = false;                           // un mouvement a été préparé par j / jp
int32_t departPrevu[NB];
int32_t ciblesPas[NB];
double dureePrevueS = 0.0;
double vitessesRpm[NB];
bool fin_annoncee = true;

/* Mesures pendant le mouvement : mi-parcours (retard de chaque moteur sur sa consigne, sans
   être gêné par une fin lente) et erreur finale (montre si le réglage est assez ferme) */
int32_t departMesure[NB];
bool bougeMesure[NB];
double miParcoursMs[NB];
double attenduMs[NB];         // instant où la consigne du variateur passe à mi-parcours

/* ------------------------- Cinématique ------------------------- */

/* Cinématique directe de DeltaCoord : angles (degrés) -> position du plateau (mm).
   false si les barres ne peuvent pas se fermer sur le plateau (configuration impossible). */
bool directe(const double angle[3], double p[3])
{
    const double s3 = sqrt(3.0);
    const double S_PLAT = R_PLAT * 3.0 / s3;
    const double c1 = cos(radians(angle[0])), s1 = sin(radians(angle[0]));
    const double c2 = cos(radians(angle[1])), s2 = sin(radians(angle[1]));
    const double c3 = cos(radians(angle[2])), s3a = sin(radians(angle[2]));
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
        return false;                         // les sphères ne se coupent pas
    }
    const double zl = sqrt(zl2);
    double plus[3], moins[3];
    for (int k = 0; k < 3; k++) {
        const double base = A1[k] + xl * ex[k] + yl * ey[k];
        plus[k] = base + zl * ez[k];
        moins[k] = base - zl * ez[k];
    }
    const double *bas = (plus[2] < moins[2]) ? plus : moins;   // plateau sous les moteurs
    for (int k = 0; k < 3; k++) {
        p[k] = bas[k];
    }
    return true;
}

/* ------------------------- Outils ------------------------- */

double angleDe(size_t i, int32_t pas)
{
    return A6RSPlanif::angleDepuisImpulsions(pas, ZERO_PAS, SENS, pasParTour[i]);
}

int32_t pasDe(size_t i, double angle)
{
    return A6RSPlanif::impulsionsDepuisAngle(angle, ZERO_PAS, SENS, pasParTour[i]);
}

void erreurBus()
{
    Serial.printf("   ERREUR : %s (variateur %u)\n", bus.derniereErreur() ? bus.derniereErreur() : "?",
                  bus.adresseErreur());
}

/* C00.02 de chaque variateur, lu une fois */
bool connaitPasParTour()
{
    for (size_t i = 0; i < NB; i++) {
        if (pasParTour[i] <= 0 && !bus.lireImpulsionsParTour(MOTEURS[i], pasParTour[i])) {
            erreurBus();
            return false;
        }
    }
    return true;
}

bool lireAngles(int32_t pos[NB], double angle[NB])
{
    if (!(connaitPasParTour() && bus.lirePositions(MOTEURS, NB, pos))) {
        erreurBus();
        return false;
    }
    for (size_t i = 0; i < NB; i++) {
        angle[i] = angleDe(i, pos[i]);
    }
    return true;
}

void afficherPositions()
{
    int32_t pos[NB];
    double angle[NB];
    if (!lireAngles(pos, angle)) {
        return;
    }
    for (size_t i = 0; i < NB; i++) {
        uint16_t etat = 0;
        bus.lireEtat(MOTEURS[i], etat);
        Serial.printf("   M%u : %6ld pas  %+7.2f°  %s\n", MOTEURS[i], (long)pos[i], angle[i],
                      etat == 2 ? "SOUS COUPLE" : (etat == 3 ? "DÉFAUT" : "hors couple"));
    }
    double p[3];
    if (directe(angle, p)) {
        Serial.printf("   Plateau : x %.1f  y %.1f  z %.1f mm\n", p[0], p[1], p[2]);
    } else {
        Serial.println("   Plateau : angles impossibles pour le delta (vérifier le zéro)");
    }
}

/* ------------------------- Commandes ------------------------- */

/* Prépare un mouvement vers cible[] (degrés) : vérifications, durée, vitesses, plan affiché */
void preparer(const double cible[NB])
{
    prevu = false;
    int32_t pos[NB];
    double depart[NB];
    if (!lireAngles(pos, depart)) {
        return;
    }
    for (size_t i = 0; i < NB; i++) {
        if (cible[i] < ANGLE_MIN_DEG || cible[i] > ANGLE_MAX_DEG) {
            Serial.printf("   REFUSÉ : M%u vers %.2f°, hors de [%.0f°, %.0f°] (ANGLE_MIN_DEG / ANGLE_MAX_DEG)\n",
                          MOTEURS[i], cible[i], ANGLE_MIN_DEG, ANGLE_MAX_DEG);
            return;
        }
    }
    /* Chemin (interpolation des angles) : chaque point doit être possible pour le delta */
    constexpr int ETAPES = 40;
    for (int k = 0; k <= ETAPES; k++) {
        double a[NB], p[3];
        for (size_t i = 0; i < NB; i++) {
            a[i] = depart[i] + (cible[i] - depart[i]) * k / ETAPES;
        }
        if (!directe(a, p)) {
            Serial.printf("   REFUSÉ : configuration impossible pour le delta sur le chemin, vers "
                          "(%.1f°, %.1f°, %.1f°)\n", a[0], a[1], a[2]);
            return;
        }
    }
    /* Durée : le bras qui a le plus à faire, à VITESSE_MAX_DEG_S et ACCEL_DEG_S2 */
    double T = DUREE_MIN_S;
    for (size_t i = 0; i < NB; i++) {
        T = max(T, A6RSPlanif::tempsMinTrapeze(fabs(cible[i] - depart[i]), VITESSE_MAX_DEG_S, ACCEL_DEG_S2));
    }
    double pDep[3], pArr[3];
    directe(depart, pDep);
    directe(cible, pArr);
    Serial.printf("   PLAN (tapez go pour lancer) : durée %.2f s\n", T);
    for (size_t i = 0; i < NB; i++) {
        departPrevu[i] = pos[i];
        ciblesPas[i] = pasDe(i, cible[i]);
        vitessesRpm[i] = A6RSPlanif::vitesseCroisiere(fabs(cible[i] - depart[i]), T, ACCEL_DEG_S2) / 6.0;
        Serial.printf("   M%u : %+7.2f° -> %+7.2f°   (%ld -> %ld pas)   croisière %.1f°/s\n", MOTEURS[i],
                      depart[i], cible[i], (long)pos[i], (long)ciblesPas[i], vitessesRpm[i] * 6.0);
    }
    Serial.printf("   Plateau : (%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f) mm\n", pDep[0], pDep[1], pDep[2],
                  pArr[0], pArr[1], pArr[2]);
    dureePrevueS = T;
    prevu = true;
}

void lancer()
{
    if (!prevu) {
        Serial.println("   Rien de préparé : j θ1 θ2 θ3 (ou jp) d'abord.");
        return;
    }
    prevu = false;
    int32_t pos[NB];
    if (!bus.lirePositions(MOTEURS, NB, pos)) {
        erreurBus();
        return;
    }
    for (size_t i = 0; i < NB; i++) {
        if (abs(pos[i] - departPrevu[i]) > BOUGE_PAS) {
            Serial.printf("   REFUSÉ : M%u a bougé depuis le plan (%ld -> %ld pas). Refaites j.\n",
                          MOTEURS[i], (long)departPrevu[i], (long)pos[i]);
            return;
        }
    }
    /* Mi-parcours de la consigne de chaque moteur : mêmes calculs (vitesse entière, rampe)
       que lancerArticulaire */
    for (size_t i = 0; i < NB; i++) {
        departMesure[i] = pos[i];
        miParcoursMs[i] = -1.0;
        attenduMs[i] = -1.0;
        const int32_t d = abs(ciblesPas[i] - pos[i]);
        bougeMesure[i] = d > 2 * TOLERANCE_PAS;   // un moteur déjà arrivé n'a rien à mesurer
        uint16_t v = 1;
        uint32_t r = 0;
        if (bougeMesure[i] && A6RSPlanif::vitesseEtRampe(d, dureePrevueS * 1000.0, vitessesRpm[i], pasParTour[i],
                                                         bus.vitesseLimiteRpm, bus.rampeJusqua1000Rpm, v, r)) {
            attenduMs[i] = A6RSPlanif::dureeProfil(d, v, r, pasParTour[i], bus.rampeJusqua1000Rpm) / 2.0;
        }
    }
    if (!bus.lancerArticulaire(MOTEURS, NB, ciblesPas, dureePrevueS * 1000.0, vitessesRpm, suivi)) {
        erreurBus();
        return;
    }
    fin_annoncee = false;
    Serial.println("   Départ (stop + Entrée pour arrêter, bras tenus)");
}

/* Pendant le mouvement : instant où chaque moteur passe la moitié de son trajet */
void mesurerMiParcours()
{
    for (size_t i = 0; i < NB; i++) {
        if (!bougeMesure[i] || miParcoursMs[i] >= 0.0) {
            continue;
        }
        int32_t p;
        if (bus.lirePosition(MOTEURS[i], p) && 2 * abs(p - departMesure[i]) >= abs(ciblesPas[i] - departMesure[i])) {
            miParcoursMs[i] = (micros() - suivi.departUs[i]) / 1000.0;
        }
    }
}

/* Après le mouvement : retard de chaque moteur sur sa consigne, et erreur finale */
void afficherDiagnostic()
{
    double retardMin = 1e9, retardMax = -1e9;
    for (size_t i = 0; i < NB; i++) {
        if (bougeMesure[i] && miParcoursMs[i] >= 0.0 && attenduMs[i] >= 0.0) {
            const double retard = miParcoursMs[i] - attenduMs[i];
            retardMin = min(retardMin, retard);
            retardMax = max(retardMax, retard);
            Serial.printf("   M%u mi-parcours à %.0f ms, consigne à %.0f ms : retard %+.0f ms\n", MOTEURS[i],
                          miParcoursMs[i], attenduMs[i], retard);
        }
    }
    if (retardMax - retardMin > 300.0) {
        Serial.println("   Retards très différents d'un moteur à l'autre : comparer les variateurs (regl).");
    }
    int32_t pos[NB];
    if (bus.lirePositions(MOTEURS, NB, pos)) {
        Serial.print("   Erreur finale :");
        for (size_t i = 0; i < NB; i++) {
            const int32_t e = pos[i] - ciblesPas[i];
            Serial.printf("  M%u %+ld pas (%+.2f°)", MOTEURS[i], (long)e, e * 360.0 / pasParTour[i]);
        }
        Serial.println();
    }
}

/* ------------------------- Réglages des variateurs ------------------------- */

/* Paramètres montrés par regl et modifiables par set (valeurs brutes, comme au panneau).
   prudence : +1 = monter au plus x2 par commande (gains), -1 = descendre au plus /2 (temps
   d'intégrale), 0 = libre dans [mini, maxi]. Les "At stop" ne s'écrivent que hors couple. */
struct Parametre {
    uint16_t registre;
    const char *nom;
    const char *role;
    bool ecrivable;
    uint16_t mini, maxi;
    int8_t prudence;
};
const Parametre PARAMETRES[] = {
    {0x0004, "C00.04", "auto-réglage (0 manuel, 1 standard, 2 positionnement)", false, 0, 2, 0},
    {0x0005, "C00.05", "rigidité (1 à 31, défaut 12) : SEULEMENT si C00.04 = 1", true, 1, 31, 0},
    {0x0006, "C00.06", "rapport d'inertie (%, 3000 = 30 fois le moteur)", true, 0, 12000, 1},
    {0x0100, "C01.00", "gain de position 1 (0,1 rad/s, défaut 400)", true, 1, 20000, 1},
    {0x0101, "C01.01", "gain de vitesse 1 (0,1 Hz, défaut 250)", true, 1, 20000, 1},
    {0x0102, "C01.02", "intégrale de vitesse 1 (0,01 ms, défaut 3184)", true, 1, 51200, -1},
    {0x0103, "C01.03", "filtre de couple 1 (Hz, défaut 200) : plus bas = moins de sifflement", true, 20, 16000, -1},
    {0x0130, "C01.30", "notch adaptatif (0 non, 1 un, 2 deux, 3 remise à 0, 4 mesure seule)", true, 0, 4, 0},
    {0x0132, "C01.32", "fréquence de résonance mesurée (Hz, lecture seule)", false, 0, 0, 0},
    {0x0133, "C01.33", "amplitude de la résonance mesurée (0,1 %, lecture seule)", false, 0, 0, 0},
    {0x0140, "C01.40", "notch 1 : fréquence (Hz, 8000 = inactif)", false, 0, 0, 0},
    {0x0143, "C01.43", "notch 2 : fréquence (Hz, 8000 = inactif)", false, 0, 0, 0},
    {0x0108, "C01.08", "gain de position 2 (0,1 rad/s)", false, 0, 0, 0},
    {0x0109, "C01.09", "gain de vitesse 2 (0,1 Hz)", false, 0, 0, 0},
    {0x0138, "C01.38", "mode de commutation de gains (défaut 0)", false, 0, 0, 0},
    {0x0113, "C01.13", "anticipation de vitesse : source (0 aucune, 1 interne) At stop", true, 0, 4, 0},
    {0x0114, "C01.14", "anticipation de vitesse (0,1 %)", true, 0, 2000, 0},
    {0x0120, "C01.20", "filtre de consigne, moyenne A (0,1 ms, défaut 0) At stop", true, 0, 1280, 0},
    {0x0121, "C01.21", "filtre de consigne, moyenne B (0,1 ms, défaut 0) At stop", true, 0, 1280, 0},
    {0x0122, "C01.22", "filtre de consigne, passe-bas A (0,1 ms, défaut 0) At stop", true, 0, 65535, 0},
    {0x0123, "C01.23", "filtre de consigne, passe-bas B (0,1 ms, défaut 0) At stop", true, 0, 65535, 0},
    {0x1100, "C11.00", "mode des segments (4 enchaînés, 0 avec attente)", false, 0, 0, 0},
};
constexpr uint16_t STOCKAGE_MODBUS = 0x0A05;  // C0A.05 : 0 = écritures Modbus NON gardées

/* Changements faits par set : valeur d'origine (avant le 1er set) et valeur actuelle */
struct Changement {
    const Parametre *parametre;
    uint16_t origine[NB];
    uint16_t actuelle[NB];
    bool change[NB];
};
Changement changements[sizeof(PARAMETRES) / sizeof(PARAMETRES[0])];
size_t nbChangements = 0;

/* Dernier set réussi : ce que annule (ou la surveillance des oscillations) remet */
struct DernierSet {
    const Parametre *parametre = nullptr;
    uint16_t avant[NB];
    bool fait[NB];
};
DernierSet dernierSet;

const Parametre *trouverParametre(uint16_t registre)
{
    for (const Parametre &p : PARAMETRES) {
        if (p.registre == registre) {
            return &p;
        }
    }
    return nullptr;
}

/* set Cxx.yy valeur [moteur] : écrit le paramètre sur les 3 variateurs (ou un seul), relit pour
   vérifier, et retient la valeur d'origine pour modifs et retour */
void commandeSet(const char *texte)
{
    unsigned groupe = 0, indice = 0;
    long valeur = 0;
    int moteur = 0;
    const int lus = sscanf(texte, "set c%2x.%2x %ld %d", &groupe, &indice, &valeur, &moteur);
    if (lus < 3) {
        Serial.println("   Écrire : set C01.00 200 (les 3 variateurs) ou set C01.00 200 2 (variateur 2 seul)");
        return;
    }
    const Parametre *p = trouverParametre((uint16_t)((groupe << 8) | indice));
    if (p == nullptr || !p->ecrivable) {
        Serial.println("   Paramètre non modifiable ici. Modifiables : C00.05 C00.06 C01.00 C01.01 C01.02 C01.03 "
                       "C01.13 C01.14 C01.20 à C01.23 C01.30");
        return;
    }
    if (valeur < p->mini || valeur > p->maxi) {
        Serial.printf("   %s : valeur entre %u et %u\n", p->nom, p->mini, p->maxi);
        return;
    }
    if (lus == 4 && (moteur < 1 || moteur > 255)) {
        Serial.println("   Moteur : son adresse (1, 2 ou 3)");
        return;
    }
    /* Changement déjà commencé pour ce paramètre, sinon un nouveau */
    Changement *c = nullptr;
    for (size_t k = 0; k < nbChangements; k++) {
        if (changements[k].parametre == p) {
            c = &changements[k];
        }
    }
    const bool nouveau = c == nullptr;
    if (nouveau) {
        c = &changements[nbChangements++];
        c->parametre = p;
        for (size_t i = 0; i < NB; i++) {
            c->change[i] = false;
        }
    }
    bool unFait = false;
    DernierSet ceSet;
    ceSet.parametre = p;
    for (size_t i = 0; i < NB; i++) {
        ceSet.fait[i] = false;
    }
    for (size_t i = 0; i < NB; i++) {
        if (lus == 4 && MOTEURS[i] != moteur) {
            continue;
        }
        uint16_t avant;
        if (!bus.lireParametre(MOTEURS[i], p->registre, avant)) {
            erreurBus();
            continue;
        }
        if (p->prudence > 0 && avant > 0 && valeur > 2L * avant) {
            Serial.printf("   M%u : %s %u -> %ld refusé : au plus x2 par commande (%u), par prudence\n", MOTEURS[i],
                          p->nom, avant, valeur, (unsigned)min(2L * avant, (long)p->maxi));
            continue;
        }
        if (p->prudence < 0 && valeur < avant / 2) {
            Serial.printf("   M%u : %s %u -> %ld refusé : au plus /2 par commande (%u), par prudence\n", MOTEURS[i],
                          p->nom, avant, valeur, (unsigned)(avant / 2));
            continue;
        }
        uint16_t apres;
        if (!bus.ecrireParametre(MOTEURS[i], p->registre, (uint16_t)valeur)
            || !bus.lireParametre(MOTEURS[i], p->registre, apres)) {
            erreurBus();
            continue;
        }
        if (!c->change[i]) {
            c->origine[i] = avant;
            c->change[i] = true;
        }
        c->actuelle[i] = apres;
        ceSet.avant[i] = avant;
        ceSet.fait[i] = true;
        unFait = true;
        Serial.printf("   M%u : %s %u -> %u%s\n", MOTEURS[i], p->nom, avant, apres,
                      apres == valeur ? "" : "  (le variateur n'a pas pris la valeur demandée)");
    }
    if (!unFait) {
        if (nouveau) {
            nbChangements--;                  // rien d'écrit : pas de changement à retenir
        }
        return;
    }
    dernierSet = ceSet;
    uint16_t stockage = 0, mode = 1;
    if (bus.lireParametre(MOTEURS[0], STOCKAGE_MODBUS, stockage)) {
        Serial.println(stockage == 0 ? "   Temporaire (C0A.05 = 0) : perdu à l'extinction du variateur. modifs : les "
                                       "valeurs à recopier au panneau ; retour : revenir aux valeurs d'avant."
                                     : "   C0A.05 = 1 : le variateur l'a ENREGISTRÉ (gardé après extinction).");
    }
    if (p->registre == 0x0005 && bus.lireParametre(MOTEURS[0], 0x0004, mode) && mode != 1) {
        Serial.printf("   Attention : C00.04 = %u, la rigidité C00.05 n'a d'effet qu'avec C00.04 = 1.\n", mode);
    }
}

/* modifs : ce qui a été changé par set, à recopier au panneau pour le garder */
void afficherChangements()
{
    bool aucun = true;
    for (size_t k = 0; k < nbChangements; k++) {
        for (size_t i = 0; i < NB; i++) {
            aucun = aucun && !changements[k].change[i];
        }
    }
    if (aucun) {
        Serial.println("   Aucun paramètre changé par set (ou tous remis à leur valeur d'origine).");
        return;
    }
    Serial.println("   Changé par set (origine -> actuel). À entrer au panneau de chaque variateur pour le garder :");
    for (size_t k = 0; k < nbChangements; k++) {
        const Changement &c = changements[k];
        bool un = false;
        for (size_t i = 0; i < NB; i++) {
            un = un || c.change[i];
        }
        if (!un) {
            continue;                         // revenu à sa valeur d'origine (annule)
        }
        Serial.printf("   %s (%s) :", c.parametre->nom, c.parametre->role);
        for (size_t i = 0; i < NB; i++) {
            if (c.change[i]) {
                Serial.printf("  M%u %u -> %u", MOTEURS[i], c.origine[i], c.actuelle[i]);
            }
        }
        Serial.println();
    }
}

/* retour : remet les valeurs d'avant les set (par exemple si un moteur vibre) */
void retourOrigine()
{
    if (nbChangements == 0) {
        Serial.println("   Rien à remettre.");
        return;
    }
    bool tout = true;
    for (size_t k = 0; k < nbChangements; k++) {
        Changement &c = changements[k];
        for (size_t i = 0; i < NB; i++) {
            if (!c.change[i]) {
                continue;
            }
            if (bus.ecrireParametre(MOTEURS[i], c.parametre->registre, c.origine[i])) {
                Serial.printf("   M%u : %s remis à %u\n", MOTEURS[i], c.parametre->nom, c.origine[i]);
                c.change[i] = false;
            } else {
                erreurBus();
                tout = false;                 // gardé : retour pourra réessayer
            }
        }
    }
    if (tout) {
        nbChangements = 0;
    }
    dernierSet.parametre = nullptr;
}

/* annule : remet le paramètre du dernier set à sa valeur d'avant ce set */
bool annulerDernierSet()
{
    const Parametre *p = dernierSet.parametre;
    if (p == nullptr) {
        return false;
    }
    for (size_t i = 0; i < NB; i++) {
        if (!dernierSet.fait[i]) {
            continue;
        }
        if (!bus.ecrireParametre(MOTEURS[i], p->registre, dernierSet.avant[i])) {
            erreurBus();
            continue;
        }
        Serial.printf("   M%u : %s remis à %u\n", MOTEURS[i], p->nom, dernierSet.avant[i]);
        for (size_t k = 0; k < nbChangements; k++) {
            Changement &c = changements[k];
            if (c.parametre == p && c.change[i]) {
                c.actuelle[i] = dernierSet.avant[i];
                c.change[i] = c.actuelle[i] != c.origine[i];
            }
        }
    }
    dernierSet.parametre = nullptr;
    return true;
}

/* ------------------------- Surveillance des oscillations ------------------------- */

/* Sous couple et au repos, la position de chaque bras est lue toutes les
   SURVEILLANCE_PERIODE_MS. Un bras qui passe OSCILLATION_ALTERNANCES fois d'un côté à l'autre
   de sa position de repos, à plus de OSCILLATION_PAS, en moins de OSCILLATION_FENETRE_MS,
   oscille : le dernier set est annulé tout de suite (puis tous les set si ça continue).
   Pousser un bras à la main l'écarte d'un seul côté : ce n'est pas compté. */
constexpr int32_t OSCILLATION_PAS = 15;       // 0,54°
constexpr uint8_t OSCILLATION_ALTERNANCES = 4;
constexpr uint32_t OSCILLATION_FENETRE_MS = 3000;
constexpr uint32_t SURVEILLANCE_PERIODE_MS = 25;

bool surveillance = false;                    // après on, jusqu'à off
bool reposConnu = false;
int32_t repos[NB];
int8_t cote[NB];
uint8_t alternances[NB];
uint32_t debutAlternancesMs[NB];
uint32_t prochaineSurveillanceMs = 0;
uint8_t reactions = 0;                        // oscillations d'affilée (remis à 0 par un set)

void surveillerOscillations()
{
    const bool enMouvement = suivi.etat == EtatMouvement::EN_COURS || suivi.etat == EtatMouvement::FINITION;
    if (!surveillance || enMouvement || (int32_t)(millis() - prochaineSurveillanceMs) < 0) {
        return;
    }
    prochaineSurveillanceMs = millis() + SURVEILLANCE_PERIODE_MS;
    int32_t pos[NB];
    if (!bus.lirePositions(MOTEURS, NB, pos)) {
        return;
    }
    if (!reposConnu) {
        for (size_t i = 0; i < NB; i++) {
            repos[i] = pos[i];
            cote[i] = 0;
            alternances[i] = 0;
        }
        reposConnu = true;
        return;
    }
    for (size_t i = 0; i < NB; i++) {
        const int32_t ecart = pos[i] - repos[i];
        if (abs(ecart) <= OSCILLATION_PAS) {
            continue;
        }
        const int8_t s = ecart > 0 ? 1 : -1;
        if (cote[i] != 0 && s != cote[i]) {
            if (alternances[i] == 0 || millis() - debutAlternancesMs[i] > OSCILLATION_FENETRE_MS) {
                alternances[i] = 0;
                debutAlternancesMs[i] = millis();
            }
            alternances[i]++;
        }
        cote[i] = s;
        if (alternances[i] < OSCILLATION_ALTERNANCES) {
            continue;
        }
        reactions++;
        Serial.printf("\n   OSCILLATION détectée sur M%u (%+ld pas autour de son repos).\n", MOTEURS[i], (long)ecart);
        if (reactions == 1 && annulerDernierSet()) {
            Serial.println("   Dernier set annulé. Réessayer avec un plus petit pas (+10 à 20 %).");
        } else if (reactions <= 2 && nbChangements > 0) {
            Serial.println("   Toujours : retour à toutes les valeurs d'avant les set.");
            retourOrigine();
        } else {
            Serial.println("   OSCILLATION PERSISTANTE : tenir les bras et taper off (ou arrêt d'urgence).");
        }
        reposConnu = false;
        prochaineSurveillanceMs = millis() + 1000;    // laisser l'oscillation s'éteindre
        return;
    }
}

/* Réglages d'asservissement des 3 variateurs côte à côte (lecture seule, rien n'est écrit).
   Valeurs brutes, comme au panneau. Une ligne marquée <-- diffère d'un variateur à l'autre. */
void afficherReglages()
{
    Serial.print("   Param. ");
    for (size_t i = 0; i < NB; i++) {
        Serial.printf("      M%u", MOTEURS[i]);
    }
    Serial.println();
    for (const Parametre &p : PARAMETRES) {
        uint16_t valeur[NB];
        bool lu[NB];
        bool different = false;
        Serial.printf("   %s ", p.nom);
        for (size_t i = 0; i < NB; i++) {
            lu[i] = bus.lireParametre(MOTEURS[i], p.registre, valeur[i]);
            if (lu[i]) {
                Serial.printf("  %6u", valeur[i]);
            } else {
                Serial.print("       ?");
            }
            if (i > 0 && (lu[i] != lu[0] || (lu[i] && valeur[i] != valeur[0]))) {
                different = true;
            }
        }
        Serial.printf("   %s%s\n", p.role, different ? "   <-- DIFFÉRENT" : "");
    }
    Serial.println("   (? = lecture refusée ou pas de réponse)");
}

void executer(char *ligne)
{
    while (*ligne == ' ') {
        ligne++;
    }
    for (char *p = ligne; *p; p++) {
        *p = (char)tolower((unsigned char)*p);
    }
    const bool enMouvement = suivi.etat == EtatMouvement::EN_COURS || suivi.etat == EtatMouvement::FINITION;
    if (*ligne == '\0') {
        afficherPositions();
    } else if (strcmp(ligne, "stop") == 0) {
        if (!bus.arreterMouvement(suivi)) {
            erreurBus();
        }
        Serial.println("   Arrêté : moteurs sous couple, bras tenus.");
        fin_annoncee = true;
        reposConnu = false;
        afficherPositions();
    } else if (enMouvement) {
        Serial.println("   Mouvement en cours : stop pour l'arrêter, ou attendre la fin.");
    } else if (strcmp(ligne, "on") == 0) {
        if (bus.preparerRobot(MOTEURS, NB)) {
            surveillance = true;              // oscillations surveillées au repos
            reposConnu = false;
            Serial.println("   Moteurs sous couple : ils tiennent leurs bras.");
            afficherPositions();
        } else {
            erreurBus();
        }
    } else if (strcmp(ligne, "regl") == 0) {
        afficherReglages();
    } else if (strncmp(ligne, "set ", 4) == 0) {
        commandeSet(ligne);
        reactions = 0;
    } else if (strcmp(ligne, "annule") == 0) {
        if (!annulerDernierSet()) {
            Serial.println("   Aucun set à annuler.");
        }
    } else if (strcmp(ligne, "modifs") == 0) {
        afficherChangements();
    } else if (strcmp(ligne, "retour") == 0) {
        retourOrigine();
    } else if (strcmp(ligne, "go") == 0) {
        lancer();
    } else if (strcmp(ligne, "off") == 0) {
        Serial.println("   COUPURE du couple des 3 moteurs : les bras retombent.");
        prevu = false;
        surveillance = false;
        bus.couperTous(MOTEURS, NB);
    } else if (ligne[0] == 'j') {
        const bool enPas = ligne[1] == 'p';
        char *p = ligne + (enPas ? 2 : 1);
        double v[NB];
        for (size_t i = 0; i < NB; i++) {
            char *fin = nullptr;
            v[i] = strtod(p, &fin);
            if (fin == p) {
                Serial.println("   Il faut 3 valeurs : j θ1 θ2 θ3 (degrés) ou jp p1 p2 p3 (pas).");
                return;
            }
            p = fin;
        }
        if (enPas) {
            if (!connaitPasParTour()) {
                return;
            }
            for (size_t i = 0; i < NB; i++) {
                v[i] = angleDe(i, (int32_t)lround(v[i]));
            }
        }
        preparer(v);
    } else {
        Serial.println("   Commandes : on | j θ1 θ2 θ3 | jp p1 p2 p3 | go | stop | regl | set Cxx.yy v | annule | modifs | retour | off | Entrée");
    }
}

void setup()
{
    Serial.begin(115200);
    while (!Serial) {
    }
    delay(500);
    bus.begin(115200);                        // rien n'est écrit dans les variateurs ici
    bus.toleranceArrivee = TOLERANCE_PAS;
    bus.delaiArriveeMs = DELAI_ARRIVEE_MS;
    /* Même mode de segments que celui déjà réglé (par main.cpp) : sinon on (preparerRobot)
       voudrait changer C11.00, ce qui demande de couper le couple */
    uint16_t modeSegments = 4;
    if (bus.lireParametre(MOTEURS[0], 0x1100, modeSegments) && modeSegments == 0) {
        bus.attenteEntreSegments = true;
    }
    Serial.println("\n=== Mouvement articulaire des 3 bras (bibliothèque A6RS) ===");
    Serial.println("Commandes : on | j θ1 θ2 θ3 | jp p1 p2 p3 | go | stop | regl | set Cxx.yy v | annule | modifs | retour | off | Entrée");
    afficherPositions();
}

void loop()
{
    /* Suivi du mouvement, sans bloquer : stop reste possible */
    if (suivi.etat == EtatMouvement::EN_COURS) {
        mesurerMiParcours();
    }
    if (suivi.etat == EtatMouvement::EN_COURS || suivi.etat == EtatMouvement::FINITION) {
        bus.suivreMouvement(suivi);
    }
    if (!fin_annoncee && (suivi.etat == EtatMouvement::TERMINE || suivi.etat == EtatMouvement::ERREUR)) {
        fin_annoncee = true;
        if (suivi.etat == EtatMouvement::TERMINE) {
            Serial.printf("   TERMINÉ (prévu %.0f ms) :", suivi.dureePrevueMs);
            for (size_t i = 0; i < NB; i++) {
                Serial.printf("  M%u en %.0f ms", MOTEURS[i], suivi.arriveeMs[i]);
            }
            Serial.println();
        } else {
            erreurBus();
            Serial.println("   Moteurs arrêtés, toujours sous couple. Souvent : fin trop lente (réglage C00.06 /"
                           " C00.05 trop mou), le moteur peut encore arriver après.");
        }
        afficherDiagnostic();
        afficherPositions();
        reposConnu = false;                   // nouvelle position de repos
    }
    surveillerOscillations();

    static char ligne[64];
    static size_t n = 0;
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (c == '\r') {
            continue;
        }
        if (c != '\n') {
            if (n < sizeof(ligne) - 1) {
                ligne[n++] = c;
            }
            continue;
        }
        ligne[n] = '\0';
        n = 0;
        executer(ligne);
    }
}
