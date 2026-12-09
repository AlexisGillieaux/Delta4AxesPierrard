#pragma once

#include <Arduino.h>

/* Pour les fonctions ajoutées plus bas (mouvements coordonnés des tests de phase 1 à 4) */
constexpr uint8_t A6RS_MAX_SEGMENTS = 16;     // groupes de position du variateur (C11.06 ... C11.F0)
constexpr size_t A6RS_MAX_VARIATEURS = 8;     // variateurs d'un même mouvement coordonné

/* Mode de planification interne du variateur */
enum class ModePlanif : uint8_t {
    PP_ABSOLU,  // C11.00 = 3, C11.01 = 0 : un trapèze vers une position absolue (front sur DI6)
    SEGMENTS,   // C11.00 = 4, C11.01 = 1 : segments relatifs enchaînés sans arrêt (DI6 maintenue)
};

/* Robot : type de mouvement envoyé par le Raspberry Pi (ligne TYPE de fonctionrasp.py) */
enum class TypeMouvement : uint8_t {
    JOINT,      // articulaire : un trapèze par moteur (segment 1), arrivée commune
    LINEAIRE,   // linéaire : la trajectoire rééchantillonnée en 16 segments
};

/* Robot : état d'un mouvement lancé (lancerArticulaire, lancerLineaire, lancerTrajectoire) */
enum class EtatMouvement : uint8_t {
    AUCUN,      // rien de lancé
    EN_COURS,   // les moteurs bougent
    FINITION,   // tous arrivés : DI6 encore active finitionMs (derniers pas)
    TERMINE,    // fini, DI6 relâchée, moteurs sous couple à leur cible
    ARRETE,     // arrêté par arreterMouvement() : moteurs sous couple, là où ils se sont arrêtés
    ERREUR,     // voir derniereErreur() : DI6 relâchée, moteurs toujours sous couple
};

/* Robot : suivi d'un mouvement, rempli au lancement et mis à jour par suivreMouvement() */
struct A6RSSuivi {
    EtatMouvement etat = EtatMouvement::AUCUN;
    size_t n = 0;
    uint8_t adresses[A6RS_MAX_VARIATEURS] = {};
    int32_t cibles[A6RS_MAX_VARIATEURS] = {};      // positions finales (impulsions)
    uint32_t debutUs = 0;                          // micros() juste avant le premier départ
    uint32_t departUs[A6RS_MAX_VARIATEURS] = {};   // micros() du départ de chaque moteur
    double pasAvantMs[A6RS_MAX_VARIATEURS] = {};   // pas compté arrivé avant (ms depuis son départ)
    double arriveeMs[A6RS_MAX_VARIATEURS] = {};    // durée mesurée, -1 tant que pas arrivé
    double dureePrevueMs = 0.0;
    uint32_t limiteMs = 0;                         // au-delà : ERREUR (moteur pas arrivé)
    uint32_t finUs = 0;                            // micros() de l'arrivée du dernier moteur
};

/* Robot : mouvement prêt à lancer, calculé depuis une trajectoire par
   A6RSPlanif::preparerMouvement(). Quelques centaines d'octets au lieu de la trajectoire
   entière : on peut en garder plusieurs en file d'attente. */
struct A6RSMouvement {
    TypeMouvement type = TypeMouvement::JOINT;
    size_t n = 0;                                            // nombre de moteurs
    int32_t depart[A6RS_MAX_VARIATEURS] = {};                // point 0 de la trajectoire (impulsions)
    int32_t cibles[A6RS_MAX_VARIATEURS] = {};                // dernier point
    double dureeMs = 0.0;
    double vitessesRpm[A6RS_MAX_VARIATEURS] = {};            // JOINT en un trapèze : vitesse souhaitée
    // 16 segments (LINEAIRE, et JOINT si A6RS::jointEnSegments) ; dureeSegmentMs = 0 : trajectoire
    // trop courte pour 16 segments (un JOINT est alors fait en un trapèze)
    int32_t fins[A6RS_MAX_VARIATEURS][A6RS_MAX_SEGMENTS] = {};   // fins des 16 segments
    uint32_t dureeSegmentMs = 0;                             // durée d'un segment
    double ecartMaxMs = 0.0;   // écart de temps max dû aux tr/min entiers ; -1 : un segment
                               // dépasserait la vitesse limite
    double erreurMaxDeg = 0.0; // plus grand écart (degrés moteur), à un même instant, entre la
                               // position réelle d'un moteur (vitesses entières) et la trajectoire voulue
};

class A6RS {
public:
    A6RS(HardwareSerial &port, uint8_t brocheDirection);
    void begin(uint32_t debit = 115200);

    // Position absolue en pas du variateur, vitesse en tr/min, rampes en ms.
    // true confirme le déclenchement, dont le mouvement se poursuit sur le variateur.
    bool deplacerAbsolu(uint8_t adresse, int32_t position, uint16_t vitesse,
                        uint32_t accelerationMs, uint32_t decelerationMs);
    // Sélectionne le couple numérique à 0 %, avec S-ON désactivé.
    bool modeCouple(uint8_t adresse);
    bool desactiver(uint8_t adresse);

    /* -------------------------------------------------------------------------------
       AJOUTS : de quoi refaire avec la bibliothèque ce que font les tests de phase 1 à 4
       (src/test_synchro.cpp, test_articulaire.cpp, test_lineaire.cpp et test_xyz.cpp,
       qui restent des programmes autonomes et n'utilisent pas cette classe).
       - Positions en impulsions du variateur (C00.02 par tour). La conversion en angles
         des bras (zéro, sens, butées) dépend du robot : elle reste dans le programme.
       - Aucune fonction n'affiche rien : en cas d'échec (false), derniereErreur() et
         adresseErreur() disent pourquoi et pour quel variateur.
       - Attention : deplacerAbsolu() (plus haut) remet le variateur en PP absolu, en
         coupant le couple si le mode était différent (bras qui retombent).
       ------------------------------------------------------------------------------- */

    // Réglages des mouvements coordonnés
    uint16_t vitesseLimiteRpm = 60;     // sécurité : aucun moteur plus vite
    bool rampeJusqua1000Rpm = true;     // sens de C11.0A : temps pour aller de 0 à 1000 tr/min
                                        // (mesuré sur le robot le 2026-12-09 avec test_joint : le
                                        // mi-parcours de M2 suit cette hypothèse, pas l'autre)
    int32_t toleranceArrivee = 10;      // "arrivé" à moins de 10 impulsions (0,36°) de la cible
    uint32_t delaiArriveeMs = 3000;     // robot : temps laissé après la durée prévue avant de
                                        // déclarer "moteur pas arrivé à temps" (ERREUR)
    bool jointEnSegments = true;        // lancerMouvement / lancerTrajectoire : un JOINT suit la
                                        // trajectoire reçue en 16 segments, comme une ligne. Les
                                        // moteurs restent synchronisés : un trapèze par moteur ne
                                        // peut pas, à basse vitesse, durer le temps prévu (tr/min
                                        // entiers, rampe trop courte). Vu sur le robot le 2026-12-09 :
                                        // fins 1990 / 2470 / 2470 ms pour 2920 prévues.
                                        // false : un trapèze par moteur (lancerArticulaire)
    bool attenteEntreSegments = false;  // Segments en mode C11.00 = 0 (au lieu de 4) : chaque
                                        // segment est fait à une vitesse entière un peu trop
                                        // rapide, puis le moteur ATTEND (C11.0E...) l'instant
                                        // prévu. Chaque moteur repasse à l'heure aux 16 coins,
                                        // même un bras qui devrait tourner sous 1 tr/min. Prix :
                                        // le moteur s'arrête à chaque segment (mouvement par
                                        // à-coups). C11.00 est "At stop" : changer ce réglage
                                        // demande des variateurs hors couple (preparerRobot).
                                        // À valider sur le robot (pas encore essayé).

    const char *derniereErreur() const { return erreur; }
    uint8_t adresseErreur() const { return adresseEnErreur; }

    // --- Un variateur ---
    bool lireEtat(uint8_t adresse, uint16_t &etat);                     // U41.0A : 2 = en marche, 3 = défaut
    bool lirePosition(uint8_t adresse, int32_t &impulsions);            // U40.16 : position mesurée
    bool lireImpulsionsParTour(uint8_t adresse, int32_t &impulsions);   // C00.02
    // Lecture seule d'un paramètre 16 bits : Cxx.yy = registre 0xXXYY (C01.22 -> 0x0122)
    bool lireParametre(uint8_t adresse, uint16_t registre, uint16_t &valeur);
    // Écriture d'un paramètre 16 bits (réglages : gains, filtres...). Le variateur refuse un
    // paramètre "At stop" sous couple, ou une valeur hors limites. Gardée après extinction
    // seulement si C0A.05 = 1 ; avec C0A.05 = 0 (robot), elle est perdue à l'extinction.
    bool ecrireParametre(uint8_t adresse, uint16_t registre, uint16_t valeur);
    // S-ON, puis attend l'état "en marche" (1 s au plus). Coupe le moteur en cas d'échec.
    bool activer(uint8_t adresse);
    // Coupe le moteur (S-OFF) puis le configure : mode position, planification interne,
    // départ sur DI6, et le mode demandé. En SEGMENTS : nbSegments segments, rampes de
    // rampeSegmentMs entre deux segments. Le moteur reste coupé : appeler activer() ensuite.
    bool configurer(uint8_t adresse, ModePlanif mode, uint8_t nbSegments = A6RS_MAX_SEGMENTS,
                    uint32_t rampeSegmentMs = 20);
    // Même changement de mode SANS couper le couple (bras tenus). Le manuel classe C11.00
    // "At stop" : le variateur le refuse sous couple (constaté sur le robot), il faut alors
    // configurer(). Sur le robot, utiliser plutôt preparerRobot() : un seul mode, plus de changement.
    bool changerModeSousCouple(uint8_t adresse, ModePlanif mode, uint8_t nbSegments = A6RS_MAX_SEGMENTS,
                               uint32_t rampeSegmentMs = 20);
    // Mode PP : position visée (absolue), vitesse (tr/min) et rampes (ms), sans départ
    bool preparerAbsolu(uint8_t adresse, int32_t position, uint16_t vitesse,
                        uint32_t accelerationMs, uint32_t decelerationMs);
    // Mode segments : déplacement (relatif, impulsions) et vitesse (tr/min) du segment k (0 à 15)
    bool ecrireSegment(uint8_t adresse, uint8_t k, int32_t deplacement, uint16_t vitesse);
    // DI6 (C04.15). Mode PP : un front lance le mouvement. Mode segments : DI6 doit rester
    // active jusqu'à la fin, sinon le variateur abandonne le reste (manuel, tableau 4-9).
    bool ecrireDemarrage(uint8_t adresse, bool actif);
    // Registre du déplacement du segment k (manuel, tableau 8.13) : C11.06, puis C11.10,
    // C11.20 ... C11.F0. Vitesse +2, rampe d'accélération +4, de décélération +6.
    static uint16_t registreSegment(uint8_t k);

    // --- Plusieurs variateurs ensemble : adresses[0] à adresses[n - 1] ---
    bool lirePositions(const uint8_t adresses[], size_t n, int32_t positions[]);
    bool tousEnMarche(const uint8_t adresses[], size_t n);
    bool activerTous(const uint8_t adresses[], size_t n);   // S-ON de tous ; coupe tout en cas d'échec
    bool couperTous(const uint8_t adresses[], size_t n);    // S-OFF de tous, même si l'un échoue

    // ATTENTION, robot : mouvementPP et mouvementArticulaire utilisent le mode PP. Avec des
    // lignes droites (mode segments) entre deux, il faudrait changer de mode, donc couper le
    // couple. Sur le robot, utiliser lancerArticulaire() (plus bas), en mode segments.
    // Mouvement PP synchronisé (phase 1) : chaque moteur va de departs[i] à cibles[i]
    // (absolues) en dureeMs, à une vitesse proche de vitessesSouhaitees[i] (tr/min, non
    // entière) : la vitesse est arrondie et la rampe ajustée pour que tous arrivent
    // ensemble. Variateurs en PP_ABSOLU et sous couple. Lance les départs et rend la main
    // sans attendre (voir attendreArrivees). departUs[i] : micros() du départ du moteur i.
    // vitesses[] et rampes[] (facultatifs) reçoivent ce qui a été envoyé.
    bool mouvementPP(const uint8_t adresses[], size_t n, const int32_t departs[],
                     const int32_t cibles[], double dureeMs, const double vitessesSouhaitees[],
                     uint32_t departUs[], uint16_t vitesses[] = nullptr, uint32_t rampes[] = nullptr);
    // Mouvement articulaire (phases 2 et 4, comme jointmotangles_trapezoidal et la
    // commande J) : durée dureeS (s), accélération accelDegS2 (°/s²). Lit les positions de
    // départ (departs[]) puis appelle mouvementPP.
    bool mouvementArticulaire(const uint8_t adresses[], size_t n, const int32_t cibles[],
                              double dureeS, double accelDegS2, uint32_t departUs[], int32_t departs[],
                              uint16_t vitesses[] = nullptr, uint32_t rampes[] = nullptr);
    // Ligne droite (phases 3 et 4, commande L) : fins[i][k] = position absolue du moteur i
    // à la fin du segment k, un segment toutes les dureeSegmentMs. Variateurs en SEGMENTS
    // (même nbSegments) et sous couple. Écrit les segments puis active DI6, QUI RESTE
    // ACTIVE : appeler terminerSegments() après l'arrivée. debutDernierMs[i] : début prévu
    // du dernier segment du moteur i, à passer à attendreArrivees. ecartMaxMs (facultatif) :
    // écart de temps maximal dû aux tr/min entiers.
    bool lancerSegments(const uint8_t adresses[], size_t n, const int32_t fins[][A6RS_MAX_SEGMENTS],
                        uint8_t nbSegments, uint32_t dureeSegmentMs, uint32_t departUs[],
                        double debutDernierMs[], double *ecartMaxMs = nullptr);
    // Après l'arrivée : laisse finir les derniers pas (attenteMs) puis relâche DI6
    bool terminerSegments(const uint8_t adresses[], size_t n, uint32_t attenteMs = 300);
    // Lit les positions en boucle jusqu'à ce que chaque moteur soit à moins de
    // toleranceArrivee de cibles[i], ou limiteMs après le premier départ. Un moteur n'est
    // pas compté arrivé avant pasAvantMs[i] ms depuis son départ (nullptr : dès le départ).
    // arriveeMs[i] : durée mesurée, -1 si pas arrivé. Retourne true si tous sont arrivés.
    bool attendreArrivees(const uint8_t adresses[], size_t n, const int32_t cibles[],
                          const uint32_t departUs[], const double pasAvantMs[], uint32_t limiteMs,
                          double arriveeMs[]);

    /* -------------------------------------------------------------------------------
       ROBOT (main.cpp) : mouvements articulaires ET linéaires SANS COUPER LE COUPLE ENTRE EUX
       C11.00 à C11.05 ne se changent que moteur coupé ("At stop") : passer du mode PP
       (articulaire) au mode segments (linéaire) faisait retomber les bras. Ici, tout se fait
       en mode segments, réglé une seule fois par preparerRobot() ; chaque mouvement ne
       réécrit que les 16 groupes de segments, ce que le variateur accepte sous couple :
         - articulaire : le segment 1 fait tout le trapèze, les segments 2 à 16 sont vides ;
         - linéaire : 16 segments de même durée.
       Les fonctions lancerXxx() rendent la main dès le départ : appeler suivreMouvement()
       souvent (dans loop()), ou attendreFin() pour attendre.

       COUPLE DE MAINTIEN : aucune de ces fonctions ne coupe le couple (S-OFF). Un arrêt
       (arreterMouvement, erreur, moteur en retard) relâche seulement DI6 : le variateur
       abandonne le déplacement et le moteur TIENT sa position. Seule exception :
       preparerRobot(..., true), pour un variateur sous couple mais mal réglé.
       Ne pas utiliser sur le robot les fonctions plus haut qui coupent le couple :
       configurer(), couperTous(), deplacerAbsolu() et modeCouple() (S-OFF voulu),
       activer() et activerTous() (S-OFF en cas d'échec ; activerTous coupe TOUS les moteurs).
       Un variateur en défaut coupe lui-même son moteur : seul un frein le retient alors.
       ------------------------------------------------------------------------------- */
    uint32_t finitionMs = 300;      // DI6 gardée active après l'arrivée (derniers pas)
    int32_t ecartDepartMax = 50;    // trajectoire refusée si son point 0 est à plus de 50 impulsions
                                    // (1,8°) de la position réelle (sécurité : pas de saut)

    // Règle chaque variateur pour les segments (C11.00 = 4, relatif, 16 groupes mis à 0,
    // rampes rampeSegmentMs), puis met tous les moteurs sous couple. Un variateur coupé
    // (rallumé) est réglé ; un variateur déjà réglé et sous couple n'est pas touché
    // (Teensy redémarré : aucun bras ne retombe). Un variateur SOUS COUPLE mais mal réglé
    // (laissé en mode PP par un autre programme) est refusé (false), car le régler couperait
    // son couple : autoriserCoupure = true le permet, bras tenu. Si un variateur ne passe pas
    // en marche (défaut), les autres restent sous couple.
    bool preparerRobot(const uint8_t adresses[], size_t n, uint32_t rampeSegmentMs = 20,
                       bool autoriserCoupure = false);
    // Articulaire : chaque moteur va de sa position actuelle à cibles[i] (absolue, impulsions)
    // en dureeMs, à une vitesse proche de vitessesSouhaiteesRpm[i] (la rampe est ajustée pour
    // que tous arrivent ensemble). Le variateur fait le trapèze dans le segment 1.
    bool lancerArticulaire(const uint8_t adresses[], size_t n, const int32_t cibles[], double dureeMs,
                           const double vitessesSouhaiteesRpm[], A6RSSuivi &suivi);
    // Linéaire : fins[i][k] = position absolue du moteur i à la fin du segment k, 16 segments
    // de dureeSegmentMs.
    bool lancerLineaire(const uint8_t adresses[], size_t n, const int32_t fins[][A6RS_MAX_SEGMENTS],
                        uint32_t dureeSegmentMs, A6RSSuivi &suivi);
    // Trajectoire du Raspberry Pi (matrice de mouvementJoint / mouvementLineaire) :
    // positions[p * n + i] = position absolue (impulsions) du moteur i au point p, nbPoints
    // points espacés de pasMs, le point 0 étant le départ. LINEAIRE, et JOINT si
    // jointEnSegments (défaut) : lancerLineaire avec la trajectoire rééchantillonnée en 16
    // segments. JOINT sinon : lancerArticulaire vers le dernier point.
    bool lancerTrajectoire(const uint8_t adresses[], size_t n, TypeMouvement type, const int32_t positions[],
                           size_t nbPoints, double pasMs, A6RSSuivi &suivi);
    // Lance un mouvement préparé par A6RSPlanif::preparerMouvement() (lancerTrajectoire en
    // deux temps : préparer à la réception, lancer plus tard, par exemple depuis une file
    // d'attente). Refusé si les moteurs ne sont pas à moins de ecartDepartMax de son départ.
    bool lancerMouvement(const uint8_t adresses[], size_t n, const A6RSMouvement &mouvement, A6RSSuivi &suivi);
    // À appeler souvent pendant un mouvement : lit les positions des moteurs pas encore
    // arrivés, puis relâche DI6 finitionMs après la dernière arrivée. Retourne l'état :
    // EN_COURS ou FINITION tant que ce n'est pas fini, puis TERMINE ou ERREUR.
    EtatMouvement suivreMouvement(A6RSSuivi &suivi);
    // Bloque jusqu'à la fin du mouvement : true si TERMINE
    bool attendreFin(A6RSSuivi &suivi);
    // Arrête le mouvement : DI6 relâchée, le variateur abandonne le reste du déplacement.
    // Les moteurs RESTENT SOUS COUPLE là où ils s'arrêtent (rien ne retombe).
    bool arreterMouvement(A6RSSuivi &suivi);

private:
    HardwareSerial &port;
    uint8_t brocheDirection;
    uint32_t silenceUs = 1750;
    bool initialise = false;

    bool verifierVariateur(uint8_t adresse, bool &motBasPremier);
    bool attendreEtat(uint8_t adresse, bool enMarche);
    bool lire16(uint8_t adresse, uint16_t registre, uint16_t &valeur);
    bool ecrire16(uint8_t adresse, uint16_t registre, uint16_t valeur);
    bool ecrire32(uint8_t adresse, uint16_t registre, uint32_t valeur, bool motBasPremier);
    bool transaction(uint8_t *requete, size_t taille, uint8_t *reponse, size_t attendus);

    // Ajouts
    const char *erreur = nullptr;
    uint8_t adresseEnErreur = 0;
    uint8_t ordreMotsConnu[248] = {};   // C0A.06 lu par adresse : 0 inconnu, 1 mot bas d'abord, 2 mot haut

    bool echec(uint8_t adresse, const char *message);
    bool ordreMots(uint8_t adresse, bool &motBasPremier);
    bool lire32(uint8_t adresse, uint16_t registre, uint32_t &valeur, bool motBasPremier);
    bool ecrireModePlanif(uint8_t adresse, ModePlanif mode, uint8_t nbSegments, uint32_t rampeSegmentMs);

    // Robot
    uint16_t modeSegments() const { return attenteEntreSegments ? 0 : 4; }   // C11.00 des segments
    uint32_t rampeRobotMs = 20;         // rampes des segments, fixées par preparerRobot()
    bool reglageRobot(uint8_t adresse, bool &correct);
    bool verifierRobot(uint8_t adresse);
    bool relacherDI6(A6RSSuivi &suivi);
};

/* Calculs de profils, sans Modbus (repris des tests de phase 1 à 4). d : distance en
   impulsions (> 0) ou en degrés selon la fonction ; tr/min toujours ENTIERS pour le variateur. */
namespace A6RSPlanif {
// Durée (ms) d'un mouvement PP de d impulsions à v tr/min avec des rampes de rampeMs
double dureeProfil(int32_t d, uint16_t v, uint32_t rampeMs, int32_t impulsionsParTour,
                   bool rampeJusqua1000Rpm);
// Vitesse entière v proche de vSouhaitee (tr/min) et rampe (ms) pour que le mouvement de d
// impulsions dure dureeMs. false si v dépasserait vitesseLimite.
bool vitesseEtRampe(int32_t d, double dureeMs, double vSouhaitee, int32_t impulsionsParTour,
                    uint16_t vitesseLimite, bool rampeJusqua1000Rpm, uint16_t &v, uint32_t &rampeMs);
// Segments passant par points[0] ... points[nbSegments] (impulsions), un toutes les
// dureeSegmentMs : deplacements[k], vitesses[k] entières, finsMs[k] fin réelle du segment.
// Retourne l'écart de temps maximal (ms) dû aux tr/min entiers, -1 si un segment dépasserait
// vitesseLimite.
double segments(const int32_t points[], uint8_t nbSegments, int32_t impulsionsParTour,
                uint32_t dureeSegmentMs, uint16_t vitesseLimite, int32_t deplacements[],
                uint16_t vitesses[], double finsMs[]);
// Même chose en mode C11.00 = 0 (A6RS::attenteEntreSegments) : chaque segment part et
// s'arrête (rampes de rampeMs), à la plus petite vitesse entière qui tient dans son créneau,
// puis attend attentes[k] ms pour finir à l'instant prévu (k + 1) x dureeSegmentMs.
// finsMs[k] : fin du déplacement k (avant l'attente). Retourne le plus grand retard (ms) sur
// un instant prévu, -1 si un segment dépasserait vitesseLimite.
double segmentsAvecAttente(const int32_t points[], uint8_t nbSegments, int32_t impulsionsParTour,
                           uint32_t dureeSegmentMs, uint16_t vitesseLimite, uint32_t rampeMs,
                           bool rampeJusqua1000Rpm, int32_t deplacements[], uint16_t vitesses[],
                           uint32_t attentes[], double finsMs[]);
// Comme _temps_min_trapeze, la vitesse de croisière de _profil_trapeze et _profil_trapeze
// de Coords/trajectoires4Axes.py (degrés, secondes)
double tempsMinTrapeze(double d, double vMax, double aMax);
double vitesseCroisiere(double d, double T, double a);
double profilTrapeze(double t, double d, double T, double a);
// C00.07 = 3 (absolu mono-tour) : true si a et b sont dans le même tour du codeur. Un
// mouvement qui passe par le 0 du codeur est refusé (comportement du variateur inconnu).
bool memeTour(int32_t a, int32_t b, int32_t impulsionsParTour);

// Robot : angle du bras (degrés, convention de DeltaCoord : θ = 0 bras horizontal, θ > 0
// vers le bas) <-> position du variateur (impulsions). zeroImpulsions : position à θ = 0
// (5000 si le variateur a été réglé ainsi, voir C10.0B) ; sens : +1 ou -1.
int32_t impulsionsDepuisAngle(double angleDeg, int32_t zeroImpulsions, int8_t sens, int32_t impulsionsParTour);
double angleDepuisImpulsions(int32_t impulsions, int32_t zeroImpulsions, int8_t sens, int32_t impulsionsParTour);
// Moteur i d'une trajectoire positions[p * n + i] (nbPoints points également espacés) :
// ses positions aux instants (k + 1) / 16 de la durée totale, interpolées (fins[15] = dernier point)
void finsDeSegments(const int32_t positions[], size_t nbPoints, size_t n, size_t i,
                    int32_t fins[A6RS_MAX_SEGMENTS]);
// Moteur i : plus grande vitesse moyenne (tr/min) sur une fenêtre de nbPoints / 8 points
// (la fenêtre atténue les arrondis des angles reçus au degré près)
double vitesseMaxRpm(const int32_t positions[], size_t nbPoints, size_t n, size_t i, double pasMs,
                     int32_t impulsionsParTour);
// Segments passant par points[0..nbSegments] : plus grand écart de position (impulsions), à un
// même instant, entre le mouvement réel (fins réelles finsMs, données par segments()) et le
// mouvement voulu (un segment toutes les dureeSegmentMs)
double erreurSegments(const int32_t points[], uint8_t nbSegments, uint32_t dureeSegmentMs, const double finsMs[]);
// Robot : calcule le mouvement à lancer pour une trajectoire positions[p * n + i] (voir
// lancerTrajectoire), sans Modbus. false si la trajectoire est invalide (moins de 2 points,
// pas <= 0, ligne de moins de 16 ms). En LINEAIRE, mouvement.ecartMaxMs dit à quel point les
// tr/min entiers déforment la ligne (-1 : vitesse limite dépassée).
bool preparerMouvement(TypeMouvement type, const int32_t positions[], size_t nbPoints, size_t n, double pasMs,
                       const int32_t impulsionsParTour[], uint16_t vitesseLimiteRpm, A6RSMouvement &mouvement);
}

/* =====================================================================================
   LIAISON AVEC LE RASPBERRY PI (RX/TX) : PAS DANS CETTE BIBLIOTHÈQUE
   Dans src/test_xyz.cpp, le PC envoie des lignes de texte par l'USB (Serial) : Z, P,
   J T a θ1 θ2..., L dt θ1 θ2... ×16, OFF, et reçoit "OK θ1 θ2" ou "ERREUR ...". Sur le
   robot, ce sera le Raspberry Pi sur Serial1 (RX1 = broche 0, TX1 = broche 1). Ce
   découpage du texte dépend du protocole avec le Raspberry Pi, pas des variateurs : sa
   place est dans src/main.cpp, dont menu() lit déjà Serial1. Seules les actions sur les
   moteurs sont ici.

   Exemple pour main.cpp avec le protocole de Communication/fonctionrasp.py (non testé sur
   le robot) :

     // Seuls les 3 bras sont des variateurs A6-RS. L'axe 4 (rotation du plateau) et la pince
     // sont des servos Dynamixel XC330 (autre bus, autre protocole) : pas dans cette bibliothèque.
     // const uint8_t MOTEURS[] = {1, 2, 3};                // adresses des variateurs (C0A.00)
     // const int32_t ZERO[] = {5000, 5000, 5000};          // impulsions à θ = 0 (bras horizontal)
     // const int8_t SENS[] = {1, 1, 1};                    // +1 si θ augmente avec la position
     // DMAMEM int32_t positions[9999 * 3];                 // matrice reçue, en impulsions
     // A6RSSuivi suivi;
     //
     // setup() :  busMoteurs.begin(); busMoteurs.preparerRobot(MOTEURS, 3);
     //
     // Pour chaque ligne "θ1 θ2 θ3 θ4 duree_ms" (point p, angles en centièmes de degré) entre
     // START_MATRIX et END_MATRIX :
     //     for (size_t i = 0; i < 3; i++)
     //         positions[p * 3 + i] = A6RSPlanif::impulsionsDepuisAngle(angle[i] / 100.0, ZERO[i], SENS[i], 10000);
     //
     // À END_MATRIX (type : TYPE JOINT ou TYPE LINEAIRE reçu avant START_MATRIX) :
     //     bool ok = busMoteurs.lancerTrajectoire(MOTEURS, 3, type, positions, nbPoints, duree_ms, suivi);
     //     Serial1.println(ok ? "MATRIX_DONE" : "ERROR");  // TOUT DE SUITE : le Python n'attend que 2 s
     //
     // loop() :  lire Serial1, puis
     //     if (busMoteurs.suivreMouvement(suivi) == EtatMouvement::ERREUR) { ... derniereErreur() ... }
     //
     // ATTENTION : dans fonctionrasp.py, STOP veut dire "fin de la communication", envoyé
     // juste après MATRIX_DONE, pendant que le robot bouge. Répondre STOPPED SANS appeler
     // arreterMouvement(), sinon chaque mouvement serait abandonné aussitôt lancé.

   Côté Raspberry Pi, si main.cpp accepte les mêmes commandes que test_xyz.cpp,
   Communication/test_xyz.py resservira en remplaçant PORT = None par
   PORT = "/dev/serial0" (comme controle_moteur_rasp.py).
   ===================================================================================== */
