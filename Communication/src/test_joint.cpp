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

/* Géométrie du robot (mm), comme Coords/DeltaCoord_fixed (1).py */
constexpr double W_BASE = 100.0;              // R_BASE / 2
constexpr double R_PLAT = 40.0;
constexpr double W_PLAT = 20.0;               // R_PLAT / 2
constexpr double L_BRAS = 200.0;
constexpr double L_BARRE = 430.0;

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
    if (!bus.lancerArticulaire(MOTEURS, NB, ciblesPas, dureePrevueS * 1000.0, vitessesRpm, suivi)) {
        erreurBus();
        return;
    }
    fin_annoncee = false;
    Serial.println("   Départ (stop + Entrée pour arrêter, bras tenus)");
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
        afficherPositions();
    } else if (enMouvement) {
        Serial.println("   Mouvement en cours : stop pour l'arrêter, ou attendre la fin.");
    } else if (strcmp(ligne, "on") == 0) {
        if (bus.preparerRobot(MOTEURS, NB)) {
            Serial.println("   Moteurs sous couple : ils tiennent leurs bras.");
            afficherPositions();
        } else {
            erreurBus();
        }
    } else if (strcmp(ligne, "go") == 0) {
        lancer();
    } else if (strcmp(ligne, "off") == 0) {
        Serial.println("   COUPURE du couple des 3 moteurs : les bras retombent.");
        prevu = false;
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
        Serial.println("   Commandes : on | j θ1 θ2 θ3 | jp p1 p2 p3 | go | stop | off | Entrée");
    }
}

void setup()
{
    Serial.begin(115200);
    while (!Serial) {
    }
    delay(500);
    bus.begin(115200);                        // rien n'est écrit dans les variateurs ici
    Serial.println("\n=== Mouvement articulaire des 3 bras (bibliothèque A6RS) ===");
    Serial.println("Commandes : on | j θ1 θ2 θ3 | jp p1 p2 p3 | go | stop | off | Entrée");
    afficherPositions();
}

void loop()
{
    /* Suivi du mouvement, sans bloquer : stop reste possible */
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
            Serial.println("   Moteurs arrêtés, toujours sous couple.");
        }
        afficherPositions();
    }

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
