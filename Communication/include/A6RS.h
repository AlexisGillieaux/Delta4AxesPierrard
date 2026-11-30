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
    bool rampeJusqua1000Rpm = false;    // sens de C11.0A, à confirmer (voir test_synchro.cpp)
    int32_t toleranceArrivee = 10;      // "arrivé" à moins de 10 impulsions (0,36°) de la cible

    const char *derniereErreur() const { return erreur; }
    uint8_t adresseErreur() const { return adresseEnErreur; }

    // --- Un variateur ---
    bool lireEtat(uint8_t adresse, uint16_t &etat);                     // U41.0A : 2 = en marche, 3 = défaut
    bool lirePosition(uint8_t adresse, int32_t &impulsions);            // U40.16 : position mesurée
    bool lireImpulsionsParTour(uint8_t adresse, int32_t &impulsions);   // C00.02
    // S-ON, puis attend l'état "en marche" (1 s au plus). Coupe le moteur en cas d'échec.
    bool activer(uint8_t adresse);
    // Coupe le moteur (S-OFF) puis le configure : mode position, planification interne,
    // départ sur DI6, et le mode demandé. En SEGMENTS : nbSegments segments, rampes de
    // rampeSegmentMs entre deux segments. Le moteur reste coupé : appeler activer() ensuite.
    bool configurer(uint8_t adresse, ModePlanif mode, uint8_t nbSegments = A6RS_MAX_SEGMENTS,
                    uint32_t rampeSegmentMs = 20);
    // Même changement de mode SANS couper le couple (bras tenus). Le manuel classe C11.00
    // "At stop" : le variateur le refusera peut-être (false), il faut alors configurer().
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
// Comme _temps_min_trapeze, la vitesse de croisière de _profil_trapeze et _profil_trapeze
// de Coords/trajectoires4Axes.py (degrés, secondes)
double tempsMinTrapeze(double d, double vMax, double aMax);
double vitesseCroisiere(double d, double T, double a);
double profilTrapeze(double t, double d, double T, double a);
// C00.07 = 3 (absolu mono-tour) : true si a et b sont dans le même tour du codeur. Un
// mouvement qui passe par le 0 du codeur est refusé (comportement du variateur inconnu).
bool memeTour(int32_t a, int32_t b, int32_t impulsionsParTour);
}

/* =====================================================================================
   LIAISON AVEC LE RASPBERRY PI (RX/TX) : PAS DANS CETTE BIBLIOTHÈQUE
   Dans src/test_xyz.cpp, le PC envoie des lignes de texte par l'USB (Serial) : Z, P,
   J T a θ1 θ2..., L dt θ1 θ2... ×16, OFF, et reçoit "OK θ1 θ2" ou "ERREUR ...". Sur le
   robot, ce sera le Raspberry Pi sur Serial1 (RX1 = broche 0, TX1 = broche 1). Ce
   découpage du texte dépend du protocole avec le Raspberry Pi, pas des variateurs : sa
   place est dans src/main.cpp, dont menu() lit déjà Serial1. Seules les actions sur les
   moteurs sont ici. Exemple pour la commande J (à mettre dans menu(), non testé) :

     // const uint8_t BRAS[] = {1, 2, 3};          // adresses des variateurs des bras
     // const int32_t ZERO[] = {5000, 5000, 5000}; // impulsions bras horizontal (à mesurer)
     // const int8_t SENS[] = {1, 1, 1};           // +1 si θ augmente avec le moteur
     // double v[5];                                // T, a, θ1, θ2, θ3 lus dans la ligne
     // int32_t cibles[3], departs[3];
     // uint32_t departUs[3];
     // double arrivee[3];
     // for (size_t i = 0; i < 3; i++) {
     //     cibles[i] = ZERO[i] + SENS[i] * (int32_t)lround(v[2 + i] * 10000 / 360.0);
     // }
     // bool ok = busMoteurs.mouvementArticulaire(BRAS, 3, cibles, v[0], v[1], departUs, departs)
     //           && busMoteurs.attendreArrivees(BRAS, 3, cibles, departUs, nullptr,
     //                                          (uint32_t)(v[0] * 1000) + 3000, arrivee);
     // Serial1.println(ok ? "OK" : busMoteurs.derniereErreur());

   Pour L : lancerSegments(), attendreArrivees() avec debutDernierMs, puis
   terminerSegments(). Côté Raspberry Pi, si main.cpp accepte les mêmes commandes que
   test_xyz.cpp, Communication/test_xyz.py resservira en remplaçant PORT = None par
   PORT = "/dev/serial0" (comme controle_moteur_rasp.py).
   ===================================================================================== */
