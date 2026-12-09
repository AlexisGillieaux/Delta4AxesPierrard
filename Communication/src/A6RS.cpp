#include <A6RS.h>

namespace {
constexpr uint16_t MODE = 0x0000;
constexpr uint16_t SOURCE_POSITION = 0x0300;
constexpr uint16_t SOURCE_COUPLE = 0x0340;
constexpr uint16_t CONSIGNE_COUPLE = 0x0341;
constexpr uint16_t FONCTION_DI5 = 0x0410;
constexpr uint16_t SERVO_ON = 0x0411;
constexpr uint16_t FONCTION_DI6 = 0x0414;
constexpr uint16_t DECLENCHEMENT = 0x0415;
constexpr uint16_t ETAT_SERVO = 0x410A;
constexpr uint16_t POSITION = 0x1106;
constexpr uint16_t VITESSE = 0x1108;
constexpr uint16_t ACCELERATION = 0x110A;
constexpr uint16_t DECELERATION = 0x110C;

uint8_t haut(uint16_t mot) { return mot >> 8; }
uint8_t bas(uint16_t mot) { return mot & 0xFF; }

uint16_t crc16(const uint8_t *octets, size_t taille)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < taille; ++i) {
        crc ^= octets[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
        }
    }
    return crc;
}
}

A6RS::A6RS(HardwareSerial &port, uint8_t brocheDirection)
    : port(port), brocheDirection(brocheDirection)
{
}

void A6RS::begin(uint32_t debit)
{
    pinMode(brocheDirection, OUTPUT);
    digitalWrite(brocheDirection, LOW);
    initialise = debit != 0;
    if (initialise) {
        silenceUs = debit > 19200 ? 1750 : (38500000 / debit + 1);
        port.begin(debit, SERIAL_8N1);
    }
}

bool A6RS::transaction(uint8_t *requete, size_t taille, uint8_t *reponse, size_t attendus)
{
    if (!initialise || requete[0] == 0 || requete[0] > 247) {
        return false;
    }

    const uint16_t crc = crc16(requete, taille - 2);
    requete[taille - 2] = bas(crc);
    requete[taille - 1] = haut(crc);

    delayMicroseconds(silenceUs);
    while (port.available() > 0) {
        port.read();
    }
    digitalWrite(brocheDirection, HIGH);
    port.write(requete, taille);
    port.flush();
    digitalWrite(brocheDirection, LOW);

    size_t recus = 0;
    const uint32_t debut = millis();
    while (recus < attendus && millis() - debut < 100) {
        const int octet = port.read();
        if (octet >= 0) {
            reponse[recus++] = static_cast<uint8_t>(octet);
            if (recus == 2 && reponse[1] == (requete[1] | 0x80)) {
                attendus = 5;
            }
        }
    }
    return recus == attendus && reponse[0] == requete[0] && reponse[1] == requete[1]
        && crc16(reponse, recus - 2) == (reponse[recus - 2] | reponse[recus - 1] << 8);
}

bool A6RS::lire16(uint8_t adresse, uint16_t registre, uint16_t &valeur)
{
    uint8_t requete[] = {adresse, 0x03, haut(registre), bas(registre), 0, 1, 0, 0};
    uint8_t reponse[7];
    if (!transaction(requete, sizeof(requete), reponse, sizeof(reponse)) || reponse[2] != 2) {
        return false;
    }
    valeur = (reponse[3] << 8) | reponse[4];
    return true;
}

bool A6RS::ecrire16(uint8_t adresse, uint16_t registre, uint16_t valeur)
{
    uint8_t requete[] = {adresse, 0x06, haut(registre), bas(registre), haut(valeur), bas(valeur), 0, 0};
    uint8_t reponse[8];
    return transaction(requete, sizeof(requete), reponse, sizeof(reponse))
        && memcmp(requete + 2, reponse + 2, 4) == 0;
}

bool A6RS::ecrire32(uint8_t adresse, uint16_t registre, uint32_t valeur, bool motBasPremier)
{
    const uint16_t motBas = valeur & 0xFFFF;
    const uint16_t motHaut = valeur >> 16;
    const uint16_t premier = motBasPremier ? motBas : motHaut;
    const uint16_t second = motBasPremier ? motHaut : motBas;
    uint8_t requete[] = {adresse, 0x10, haut(registre), bas(registre), 0, 2, 4,
                         haut(premier), bas(premier), haut(second), bas(second), 0, 0};
    uint8_t reponse[8];
    return transaction(requete, sizeof(requete), reponse, sizeof(reponse))
        && memcmp(requete + 2, reponse + 2, 4) == 0;
}

bool A6RS::verifierVariateur(uint8_t adresse, bool &motBasPremier)
{
    uint16_t stockage, ordre, fonction;
    if (!lire16(adresse, 0x0A05, stockage) || stockage != 0
        || !lire16(adresse, 0x0A06, ordre) || ordre > 1
        || !lire16(adresse, FONCTION_DI5, fonction) || fonction != 1) {
        return false;
    }
    motBasPremier = ordre == 0;
    return true;
}

bool A6RS::attendreEtat(uint8_t adresse, bool enMarche)
{
    const uint32_t debut = millis();
    do {
        uint16_t etat;
        if (!lire16(adresse, ETAT_SERVO, etat) || etat > 2) {
            return false;
        }
        if (enMarche ? etat == 2 : etat == 1) {
            return true;
        }
        delay(10);
    } while (millis() - debut < 1000);
    return false;
}

bool A6RS::deplacerAbsolu(uint8_t adresse, int32_t position, uint16_t vitesse,
                           uint32_t accelerationMs, uint32_t decelerationMs)
{
    bool motBasPremier;
    if (vitesse == 0 || vitesse > 8000 || accelerationMs > 65535 || decelerationMs > 65535
        || !verifierVariateur(adresse, motBasPremier)) {
        return false;
    }

    const uint16_t configuration[][2] = {
        {MODE, 0}, {SOURCE_POSITION, 1}, {0x1100, 3}, {0x1101, 0},
        {0x1102, 0}, {FONCTION_DI6, 19}
    };
    bool aConfigurer = false;
    for (const auto &parametre : configuration) {
        uint16_t valeur;
        if (!lire16(adresse, parametre[0], valeur)) {
            return false;
        }
        aConfigurer |= valeur != parametre[1];
    }
    if (aConfigurer) {
        if (!desactiver(adresse) || !attendreEtat(adresse, false)) {
            return false;
        }
        for (const auto &parametre : configuration) {
            if (!ecrire16(adresse, parametre[0], parametre[1])) {
                return false;
            }
        }
    }

    if (!ecrire16(adresse, DECLENCHEMENT, 0)
        || !ecrire32(adresse, POSITION, static_cast<uint32_t>(position), motBasPremier)
        || !ecrire16(adresse, VITESSE, vitesse)
        || !ecrire32(adresse, ACCELERATION, accelerationMs, motBasPremier)
        || !ecrire32(adresse, DECELERATION, decelerationMs, motBasPremier)) {
        return false;
    }

    if (ecrire16(adresse, SERVO_ON, 1) && attendreEtat(adresse, true)
        && ecrire16(adresse, DECLENCHEMENT, 1)) {
        delay(10);
        if (ecrire16(adresse, DECLENCHEMENT, 0)) {
            return true;
        }
    }
    desactiver(adresse);
    return false;
}

bool A6RS::modeCouple(uint8_t adresse)
{
    bool motBasPremier;
    return verifierVariateur(adresse, motBasPremier)
        && desactiver(adresse) && attendreEtat(adresse, false)
        && ecrire16(adresse, SOURCE_COUPLE, 0)
        && ecrire16(adresse, CONSIGNE_COUPLE, 0)
        && ecrire16(adresse, MODE, 2);
}

bool A6RS::desactiver(uint8_t adresse)
{
    return ecrire16(adresse, SERVO_ON, 0);
}

/* =====================================================================================
   AJOUTS : fonctions des tests de phase 1 à 4 (voir A6RS.h). Les fonctions ci-dessus
   ne sont pas modifiées.
   ===================================================================================== */

namespace {
constexpr uint16_t IMPULSIONS_TOUR = 0x0002;    // C00.02 : U32
constexpr uint16_t PLAN_MODE = 0x1100;          // C11.00 : 3 = PP, 4 = segments enchaînés
constexpr uint16_t PLAN_TYPE = 0x1101;          // C11.01 : 0 = absolu, 1 = relatif
constexpr uint16_t PLAN_PREMIER = 0x1103;       // C11.03 : premier segment
constexpr uint16_t PLAN_DERNIER = 0x1104;       // C11.04 : dernier segment
constexpr uint16_t PLAN_REPRISE = 0x1105;       // C11.05 : 1 = chaque départ reprend au 1er segment
constexpr uint16_t POSITION_MESUREE = 0x4016;   // U40.16 : I32
}

bool A6RS::echec(uint8_t adresse, const char *message)
{
    erreur = message;
    adresseEnErreur = adresse;
    return false;
}

/* C0A.06 (ordre des mots 32 bits) de chaque variateur, lu une seule fois */
bool A6RS::ordreMots(uint8_t adresse, bool &motBasPremier)
{
    if (adresse == 0 || adresse > 247) {
        return echec(adresse, "adresse de variateur invalide");
    }
    if (ordreMotsConnu[adresse] == 0) {
        bool basPremier;
        if (!verifierVariateur(adresse, basPremier)) {
            return echec(adresse, "variateur muet ou mal réglé (C0A.05 = 0, C0A.06 = 0 ou 1, C04.10 = 1)");
        }
        ordreMotsConnu[adresse] = basPremier ? 1 : 2;
    }
    motBasPremier = ordreMotsConnu[adresse] == 1;
    return true;
}

bool A6RS::lire32(uint8_t adresse, uint16_t registre, uint32_t &valeur, bool motBasPremier)
{
    uint8_t requete[] = {adresse, 0x03, haut(registre), bas(registre), 0, 2, 0, 0};
    uint8_t reponse[9];
    if (!transaction(requete, sizeof(requete), reponse, sizeof(reponse)) || reponse[2] != 4) {
        return false;
    }
    const uint32_t premier = (reponse[3] << 8) | reponse[4];
    const uint32_t second = (reponse[5] << 8) | reponse[6];
    valeur = motBasPremier ? (second << 16) | premier : (premier << 16) | second;
    return true;
}

/* ------------------------------- Un variateur ------------------------------- */

bool A6RS::lireEtat(uint8_t adresse, uint16_t &etat)
{
    return lire16(adresse, ETAT_SERVO, etat) || echec(adresse, "lecture de l'état (U41.0A) impossible");
}

bool A6RS::lireParametre(uint8_t adresse, uint16_t registre, uint16_t &valeur)
{
    return lire16(adresse, registre, valeur) || echec(adresse, "lecture du paramètre impossible");
}

bool A6RS::ecrireParametre(uint8_t adresse, uint16_t registre, uint16_t valeur)
{
    /* Comme ecrire16, mais garde la réponse d'erreur du variateur (code d'exception Modbus)
       pour dire POURQUOI il refuse */
    uint8_t requete[] = {adresse, 0x06, haut(registre), bas(registre), haut(valeur), bas(valeur), 0, 0};
    uint8_t reponse[8] = {};
    if (transaction(requete, sizeof(requete), reponse, sizeof(reponse)) && memcmp(requete + 2, reponse + 2, 4) == 0) {
        return true;
    }
    if (reponse[0] == adresse && reponse[1] == (0x06 | 0x80)) {
        switch (reponse[2]) {
        case 1:
            return echec(adresse, "refusé, code 1 : écriture non permise par Modbus pour ce paramètre");
        case 2:
            return echec(adresse, "refusé, code 2 : ce paramètre n'existe pas sur ce variateur (adresse inconnue)");
        case 3:
            return echec(adresse, "refusé, code 3 : valeur refusée par le variateur (hors de ses limites)");
        case 4:
            return echec(adresse, "refusé, code 4 : paramètre non modifiable maintenant (\"At stop\" : couper "
                                  "le couple), ou réservé au panneau");
        default:
            return echec(adresse, "refusé par le variateur (code d'exception inconnu)");
        }
    }
    return echec(adresse, "pas de réponse correcte du variateur");
}

bool A6RS::lirePosition(uint8_t adresse, int32_t &impulsions)
{
    bool motBasPremier;
    uint32_t valeur;
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (!lire32(adresse, POSITION_MESUREE, valeur, motBasPremier)) {
        return echec(adresse, "lecture de la position (U40.16) impossible");
    }
    impulsions = static_cast<int32_t>(valeur);
    return true;
}

bool A6RS::lireImpulsionsParTour(uint8_t adresse, int32_t &impulsions)
{
    bool motBasPremier;
    uint32_t valeur;
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (!lire32(adresse, IMPULSIONS_TOUR, valeur, motBasPremier)) {
        return echec(adresse, "lecture de C00.02 impossible");
    }
    if (valeur == 0 || valeur > INT32_MAX) {
        return echec(adresse, "C00.02 = 0 : réducteur électronique, non géré");
    }
    impulsions = static_cast<int32_t>(valeur);
    return true;
}

bool A6RS::activer(uint8_t adresse)
{
    if (ecrire16(adresse, SERVO_ON, 1) && attendreEtat(adresse, true)) {
        return true;
    }
    desactiver(adresse);
    return echec(adresse, "mise sous couple impossible (défaut du variateur ?)");
}

/* Paramètres "At stop" du mode de planification, puis relecture de C11.00 et C11.01 */
bool A6RS::ecrireModePlanif(uint8_t adresse, ModePlanif mode, uint8_t nbSegments, uint32_t rampeSegmentMs)
{
    bool motBasPremier;
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (nbSegments < 1 || nbSegments > A6RS_MAX_SEGMENTS || rampeSegmentMs > 65535) {
        return echec(adresse, "nombre de segments (1 à 16) ou rampe (65535 ms au plus) invalide");
    }
    const uint16_t planification = (mode == ModePlanif::PP_ABSOLU) ? 3 : modeSegments();
    const uint16_t relatif = (mode == ModePlanif::PP_ABSOLU) ? 0 : 1;
    if (!(ecrire16(adresse, PLAN_MODE, planification) && ecrire16(adresse, PLAN_TYPE, relatif))) {
        return echec(adresse, "C11.00 ou C11.01 refusé");
    }
    if (mode == ModePlanif::SEGMENTS) {
        if (!(ecrire16(adresse, PLAN_PREMIER, 1) && ecrire16(adresse, PLAN_DERNIER, nbSegments)
              && ecrire16(adresse, PLAN_REPRISE, 1))) {
            return echec(adresse, "C11.03 à C11.05 refusés");
        }
        for (uint8_t k = 0; k < nbSegments; ++k) {
            if (!(ecrire32(adresse, registreSegment(k) + 4, rampeSegmentMs, motBasPremier)
                  && ecrire32(adresse, registreSegment(k) + 6, rampeSegmentMs, motBasPremier))) {
                return echec(adresse, "rampes des segments refusées");
            }
        }
    }
    uint16_t luMode, luType;
    if (!(lire16(adresse, PLAN_MODE, luMode) && lire16(adresse, PLAN_TYPE, luType))) {
        return echec(adresse, "relecture de C11.00 et C11.01 impossible");
    }
    if (luMode != planification || luType != relatif) {
        return echec(adresse, "C11.00 ou C11.01 relu différent de la valeur écrite");
    }
    return true;
}

bool A6RS::configurer(uint8_t adresse, ModePlanif mode, uint8_t nbSegments, uint32_t rampeSegmentMs)
{
    bool motBasPremier;
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (!(desactiver(adresse) && ecrire16(adresse, DECLENCHEMENT, 0) && attendreEtat(adresse, false))) {
        return echec(adresse, "coupure (S-OFF) non confirmée");
    }
    if (!(ecrire16(adresse, MODE, 0)                    // C00.00 = 0 : mode position
          && ecrire16(adresse, SOURCE_POSITION, 1)      // C03.00 = 1 : planification interne
          && ecrire16(adresse, FONCTION_DI6, 19))) {    // C04.14 = 19 : DI6 = départ
        return echec(adresse, "C00.00, C03.00 ou C04.14 refusé");
    }
    return ecrireModePlanif(adresse, mode, nbSegments, rampeSegmentMs);
}

bool A6RS::changerModeSousCouple(uint8_t adresse, ModePlanif mode, uint8_t nbSegments,
                                 uint32_t rampeSegmentMs)
{
    return ecrireModePlanif(adresse, mode, nbSegments, rampeSegmentMs);
}

bool A6RS::preparerAbsolu(uint8_t adresse, int32_t position, uint16_t vitesse,
                          uint32_t accelerationMs, uint32_t decelerationMs)
{
    bool motBasPremier;
    if (vitesse == 0 || vitesse > 8000 || accelerationMs > 65535 || decelerationMs > 65535) {
        return echec(adresse, "vitesse (1 à 8000 tr/min) ou rampe (65535 ms au plus) invalide");
    }
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (!(ecrire32(adresse, POSITION, static_cast<uint32_t>(position), motBasPremier)
          && ecrire16(adresse, VITESSE, vitesse)
          && ecrire32(adresse, ACCELERATION, accelerationMs, motBasPremier)
          && ecrire32(adresse, DECELERATION, decelerationMs, motBasPremier))) {
        return echec(adresse, "écriture de C11.06 à C11.0C refusée");
    }
    return true;
}

bool A6RS::ecrireSegment(uint8_t adresse, uint8_t k, int32_t deplacement, uint16_t vitesse)
{
    bool motBasPremier;
    if (k >= A6RS_MAX_SEGMENTS || vitesse == 0 || vitesse > 8000) {
        return echec(adresse, "segment (0 à 15) ou vitesse (1 à 8000 tr/min) invalide");
    }
    if (!ordreMots(adresse, motBasPremier)) {
        return false;
    }
    if (!(ecrire32(adresse, registreSegment(k), static_cast<uint32_t>(deplacement), motBasPremier)
          && ecrire16(adresse, registreSegment(k) + 2, vitesse))) {
        return echec(adresse, "écriture d'un segment refusée");
    }
    return true;
}

bool A6RS::ecrireDemarrage(uint8_t adresse, bool actif)
{
    return ecrire16(adresse, DECLENCHEMENT, actif ? 1 : 0) || echec(adresse, "écriture de DI6 (C04.15) refusée");
}

uint16_t A6RS::registreSegment(uint8_t k)
{
    return (k == 0) ? 0x1106 : static_cast<uint16_t>(0x1100 + 0x10 * k);
}

/* --------------------------- Plusieurs variateurs --------------------------- */

bool A6RS::lirePositions(const uint8_t adresses[], size_t n, int32_t positions[])
{
    for (size_t i = 0; i < n; ++i) {
        if (!lirePosition(adresses[i], positions[i])) {
            return false;
        }
    }
    return true;
}

bool A6RS::tousEnMarche(const uint8_t adresses[], size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        uint16_t etat;
        if (!lireEtat(adresses[i], etat)) {
            return false;
        }
        if (etat != 2) {
            return echec(adresses[i], etat == 3 ? "variateur en défaut (voir l'afficheur)"
                                                : "variateur pas sous couple");
        }
    }
    return true;
}

bool A6RS::activerTous(const uint8_t adresses[], size_t n)
{
    bool ok = true;
    for (size_t i = 0; i < n && ok; ++i) {
        ok = ecrire16(adresses[i], SERVO_ON, 1) || echec(adresses[i], "S-ON refusé");
    }
    bool enMarche = false;
    const uint32_t debut = millis();
    while (ok && !enMarche && millis() - debut < 1000) {
        delay(50);
        enMarche = tousEnMarche(adresses, n);
    }
    if (!enMarche) {
        const char *cause = erreur;
        const uint8_t fautif = adresseEnErreur;
        couperTous(adresses, n);
        return echec(fautif, cause);
    }
    return true;
}

bool A6RS::couperTous(const uint8_t adresses[], size_t n)
{
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {
        if (!desactiver(adresses[i])) {
            ok = echec(adresses[i], "COUPURE NON CONFIRMÉE : couper l'alimentation de ce variateur");
        }
    }
    return ok;
}

bool A6RS::mouvementPP(const uint8_t adresses[], size_t n, const int32_t departs[],
                       const int32_t cibles[], double dureeMs, const double vitessesSouhaitees[],
                       uint32_t departUs[], uint16_t vitesses[], uint32_t rampes[])
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS || !(dureeMs > 0.0)) {
        return echec(0, "nombre de variateurs (1 à 8) ou durée invalide");
    }
    if (!tousEnMarche(adresses, n)) {
        return false;
    }
    uint16_t v[A6RS_MAX_VARIATEURS] = {};
    uint32_t r[A6RS_MAX_VARIATEURS] = {};
    bool bouge[A6RS_MAX_VARIATEURS] = {};
    for (size_t i = 0; i < n; ++i) {
        uint16_t mode, type;
        int32_t pas;
        if (!(lire16(adresses[i], PLAN_MODE, mode) && lire16(adresses[i], PLAN_TYPE, type))) {
            return echec(adresses[i], "lecture de C11.00 et C11.01 impossible");
        }
        if (mode != 3 || type != 0) {
            return echec(adresses[i], "variateur pas configuré en PP_ABSOLU");
        }
        if (!lireImpulsionsParTour(adresses[i], pas)) {
            return false;
        }
        if (!A6RSPlanif::memeTour(departs[i], cibles[i], pas)) {
            return echec(adresses[i], "le mouvement passerait par le 0 du codeur (C00.07 = 3)");
        }
        const int32_t d = abs(cibles[i] - departs[i]);
        bouge[i] = d != 0;
        if (bouge[i] && !A6RSPlanif::vitesseEtRampe(d, dureeMs, vitessesSouhaitees[i], pas, vitesseLimiteRpm,
                                                    rampeJusqua1000Rpm, v[i], r[i])) {
            return echec(adresses[i], "vitesse nécessaire supérieure à vitesseLimiteRpm");
        }
    }
    for (size_t i = 0; i < n; ++i) {
        if (bouge[i] && !preparerAbsolu(adresses[i], cibles[i], v[i], r[i], r[i])) {
            return false;
        }
    }
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {                // départs l'un juste après l'autre
        departUs[i] = micros();
        if (ok && bouge[i]) {
            ok = ecrireDemarrage(adresses[i], true);
        }
    }
    delay(10);
    for (size_t i = 0; i < n; ++i) {
        ecrire16(adresses[i], DECLENCHEMENT, 0);    // le mode PP part sur le front
    }
    if (!ok) {
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        if (vitesses) {
            vitesses[i] = v[i];
        }
        if (rampes) {
            rampes[i] = r[i];
        }
    }
    return true;
}

bool A6RS::mouvementArticulaire(const uint8_t adresses[], size_t n, const int32_t cibles[],
                                double dureeS, double accelDegS2, uint32_t departUs[], int32_t departs[],
                                uint16_t vitesses[], uint32_t rampes[])
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS || !(dureeS > 0.0 && accelDegS2 > 0.0)) {
        return echec(0, "nombre de variateurs (1 à 8), durée ou accélération invalide");
    }
    if (!lirePositions(adresses, n, departs)) {
        return false;
    }
    double vSouhaitee[A6RS_MAX_VARIATEURS] = {};
    for (size_t i = 0; i < n; ++i) {
        int32_t pas;
        if (!lireImpulsionsParTour(adresses[i], pas)) {
            return false;
        }
        const double dDeg = abs(cibles[i] - departs[i]) * 360.0 / pas;
        vSouhaitee[i] = A6RSPlanif::vitesseCroisiere(dDeg, dureeS, accelDegS2) / 6.0;   // °/s -> tr/min
    }
    return mouvementPP(adresses, n, departs, cibles, dureeS * 1000.0, vSouhaitee, departUs, vitesses, rampes);
}

bool A6RS::lancerSegments(const uint8_t adresses[], size_t n, const int32_t fins[][A6RS_MAX_SEGMENTS],
                          uint8_t nbSegments, uint32_t dureeSegmentMs, uint32_t departUs[],
                          double debutDernierMs[], double *ecartMaxMs)
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS || nbSegments < 1 || nbSegments > A6RS_MAX_SEGMENTS
        || dureeSegmentMs == 0) {
        return echec(0, "nombre de variateurs (1 à 8), de segments (1 à 16) ou durée invalide");
    }
    if (!tousEnMarche(adresses, n)) {
        return false;
    }
    int32_t dep[A6RS_MAX_VARIATEURS][A6RS_MAX_SEGMENTS];
    uint16_t vit[A6RS_MAX_VARIATEURS][A6RS_MAX_SEGMENTS];
    uint32_t att[A6RS_MAX_VARIATEURS][A6RS_MAX_SEGMENTS] = {};
    double ecartMax = 0.0;
    for (size_t i = 0; i < n; ++i) {
        uint16_t mode, type, dernier;
        if (!(lire16(adresses[i], PLAN_MODE, mode) && lire16(adresses[i], PLAN_TYPE, type)
              && lire16(adresses[i], PLAN_DERNIER, dernier))) {
            return echec(adresses[i], "lecture de C11.00, C11.01 et C11.04 impossible");
        }
        if (mode != modeSegments() || type != 1 || dernier != nbSegments) {
            return echec(adresses[i], "variateur pas configuré en SEGMENTS avec ce nombre de segments");
        }
        int32_t points[A6RS_MAX_SEGMENTS + 1];
        int32_t pas;
        if (!(lirePosition(adresses[i], points[0]) && lireImpulsionsParTour(adresses[i], pas))) {
            return false;
        }
        for (uint8_t k = 0; k < nbSegments; ++k) {
            points[k + 1] = fins[i][k];
            if (!A6RSPlanif::memeTour(points[0], points[k + 1], pas)) {
                return echec(adresses[i], "le mouvement passerait par le 0 du codeur (C00.07 = 3)");
            }
        }
        double finsMs[A6RS_MAX_SEGMENTS];
        const double ecart = attenteEntreSegments
            ? A6RSPlanif::segmentsAvecAttente(points, nbSegments, pas, dureeSegmentMs, vitesseLimiteRpm, rampeRobotMs,
                                              rampeJusqua1000Rpm, dep[i], vit[i], att[i], finsMs)
            : A6RSPlanif::segments(points, nbSegments, pas, dureeSegmentMs, vitesseLimiteRpm, dep[i], vit[i], finsMs);
        if (ecart < 0.0) {
            return echec(adresses[i], "vitesse d'un segment supérieure à vitesseLimiteRpm");
        }
        ecartMax = max(ecartMax, ecart);
        /* Avant le début de son dernier segment non nul, un moteur peut passer près de sa
           position finale sans avoir fini : il ne doit pas encore être compté arrivé */
        debutDernierMs[i] = 0.0;
        for (uint8_t k = 1; k < nbSegments; ++k) {
            if (dep[i][k] != 0) {
                debutDernierMs[i] = finsMs[k - 1] + (attenteEntreSegments ? att[i][k - 1] : 0);
            }
        }
    }
    for (size_t i = 0; i < n; ++i) {
        bool motBasPremier;
        if (attenteEntreSegments && !ordreMots(adresses[i], motBasPremier)) {
            return false;
        }
        for (uint8_t k = 0; k < nbSegments; ++k) {
            if (!ecrireSegment(adresses[i], k, dep[i][k], vit[i][k])) {
                return false;
            }
            /* Mode C11.00 = 0 : attente après le segment (C11.0E, C11.18 ... : registre + 8) */
            if (attenteEntreSegments && !ecrire32(adresses[i], registreSegment(k) + 8, att[i][k], motBasPremier)) {
                return echec(adresses[i], "écriture de l'attente d'un segment refusée");
            }
        }
    }
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {                // départs l'un juste après l'autre
        departUs[i] = micros();
        if (ok) {
            ok = ecrireDemarrage(adresses[i], true);
        }
    }
    if (!ok) {
        const char *cause = erreur;
        const uint8_t fautif = adresseEnErreur;
        for (size_t i = 0; i < n; ++i) {
            ecrire16(adresses[i], DECLENCHEMENT, 0);
        }
        return echec(fautif, cause);
    }
    if (ecartMaxMs) {
        *ecartMaxMs = ecartMax;
    }
    return true;
}

bool A6RS::terminerSegments(const uint8_t adresses[], size_t n, uint32_t attenteMs)
{
    delay(attenteMs);                               // DI6 encore active : les derniers pas se font
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {
        if (!ecrireDemarrage(adresses[i], false)) {
            ok = false;
        }
    }
    return ok;
}

bool A6RS::attendreArrivees(const uint8_t adresses[], size_t n, const int32_t cibles[],
                            const uint32_t departUs[], const double pasAvantMs[], uint32_t limiteMs,
                            double arriveeMs[])
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS) {
        return echec(0, "nombre de variateurs invalide (1 à 8)");
    }
    uint32_t premierUs = departUs[0];
    for (size_t i = 0; i < n; ++i) {
        arriveeMs[i] = -1.0;
        if (static_cast<int32_t>(departUs[i] - premierUs) < 0) {
            premierUs = departUs[i];
        }
    }
    bool tousArrives = false;
    while (!tousArrives && micros() - premierUs < limiteMs * 1000ULL) {
        tousArrives = true;
        for (size_t i = 0; i < n; ++i) {
            if (arriveeMs[i] >= 0.0) {
                continue;
            }
            int32_t position;
            const bool assezTard = !pasAvantMs || (micros() - departUs[i]) / 1000.0 >= pasAvantMs[i];
            if (assezTard && lirePosition(adresses[i], position) && abs(position - cibles[i]) <= toleranceArrivee) {
                arriveeMs[i] = (micros() - departUs[i]) / 1000.0;
            } else {
                tousArrives = false;
            }
        }
    }
    if (!tousArrives) {
        for (size_t i = 0; i < n; ++i) {
            if (arriveeMs[i] < 0.0) {
                return echec(adresses[i], "moteur pas arrivé à temps");
            }
        }
    }
    return tousArrives;
}

/* ------------------------- Calculs de profils (sans Modbus) ------------------------- */

namespace A6RSPlanif {

double dureeProfil(int32_t d, uint16_t v, uint32_t rampeMs, int32_t impulsionsParTour, bool rampeJusqua1000Rpm)
{
    if (v == 0 || impulsionsParTour <= 0) {
        return 1e12;                                // jamais
    }
    const double vitesse = v * static_cast<double>(impulsionsParTour) / 60000.0;              // impulsions/ms
    const double tr = rampeJusqua1000Rpm ? rampeMs * v / 1000.0 : static_cast<double>(rampeMs);  // durée d'une rampe
    if (d >= vitesse * tr) {
        return d / vitesse + tr;                    // trapèze : rampe, vitesse constante, rampe
    }
    return 2.0 * sqrt(d * tr / vitesse);            // triangle : la vitesse v n'est jamais atteinte
}

bool vitesseEtRampe(int32_t d, double dureeMs, double vSouhaitee, int32_t impulsionsParTour,
                    uint16_t vitesseLimite, bool rampeJusqua1000Rpm, uint16_t &v, uint32_t &rampeMs)
{
    long vChoisie = lround(vSouhaitee);
    const long vMin = static_cast<long>(ceil(d * 60000.0 / (impulsionsParTour * dureeMs)));   // plus lent : en retard
    if (vChoisie < vMin) {
        vChoisie = vMin;
    }
    if (vChoisie < 1) {
        vChoisie = 1;
    }
    if (vChoisie > vitesseLimite) {
        return false;
    }
    v = static_cast<uint16_t>(vChoisie);
    uint32_t rMin = 0;
    uint32_t rMax = 65535;
    if (dureeProfil(d, v, rMax, impulsionsParTour, rampeJusqua1000Rpm) <= dureeMs) {
        rampeMs = rMax;                             // même la rampe maximale : ce moteur arrivera en avance
        return true;
    }
    while (rMax - rMin > 1) {                       // la durée augmente avec la rampe : dichotomie
        const uint32_t milieu = (rMin + rMax) / 2;
        if (dureeProfil(d, v, milieu, impulsionsParTour, rampeJusqua1000Rpm) < dureeMs) {
            rMin = milieu;
        } else {
            rMax = milieu;
        }
    }
    const double ecartMin = dureeMs - dureeProfil(d, v, rMin, impulsionsParTour, rampeJusqua1000Rpm);
    const double ecartMax = dureeProfil(d, v, rMax, impulsionsParTour, rampeJusqua1000Rpm) - dureeMs;
    rampeMs = (ecartMin <= ecartMax) ? rMin : rMax;
    return true;
}

double segments(const int32_t points[], uint8_t nbSegments, int32_t impulsionsParTour,
                uint32_t dureeSegmentMs, uint16_t vitesseLimite, int32_t deplacements[],
                uint16_t vitesses[], double finsMs[])
{
    double t = 0.0;                                 // fin réelle du segment précédent (ms)
    double ecartMax = 0.0;
    for (uint8_t k = 0; k < nbSegments; ++k) {
        deplacements[k] = points[k + 1] - points[k];
        const double d = abs(deplacements[k]);
        const double finPrevue = (k + 1) * static_cast<double>(dureeSegmentMs);
        if (deplacements[k] != 0) {                 // segment nul : supposé instantané
            /* Entre l'arrondi inférieur et supérieur, la vitesse qui fait finir le segment
               au plus près de l'instant prévu : l'écart ne s'accumule pas */
            const double budget = finPrevue - t;
            const double vIdeale = (budget > 0.0) ? d * 60000.0 / (impulsionsParTour * budget) : vitesseLimite;
            const long vBas = (vIdeale < 1.0) ? 1 : static_cast<long>(floor(vIdeale));
            const long vHaut = (vIdeale < 1.0) ? 1 : static_cast<long>(ceil(vIdeale));
            const double finBas = t + d * 60000.0 / (impulsionsParTour * vBas);
            const double finHaut = t + d * 60000.0 / (impulsionsParTour * vHaut);
            const bool garderBas = fabs(finBas - finPrevue) <= fabs(finHaut - finPrevue);
            const long v = garderBas ? vBas : vHaut;
            if (v > vitesseLimite) {
                return -1.0;
            }
            vitesses[k] = static_cast<uint16_t>(v);
            t = garderBas ? finBas : finHaut;
        } else {
            vitesses[k] = 1;
        }
        finsMs[k] = t;
        ecartMax = max(ecartMax, fabs(t - finPrevue));
    }
    return ecartMax;
}

double segmentsAvecAttente(const int32_t points[], uint8_t nbSegments, int32_t impulsionsParTour,
                           uint32_t dureeSegmentMs, uint16_t vitesseLimite, uint32_t rampeMs,
                           bool rampeJusqua1000Rpm, int32_t deplacements[], uint16_t vitesses[],
                           uint32_t attentes[], double finsMs[])
{
    double t = 0.0;                                 // début du segment k (ms)
    double retardMax = 0.0;
    for (uint8_t k = 0; k < nbSegments; ++k) {
        deplacements[k] = points[k + 1] - points[k];
        const int32_t d = abs(deplacements[k]);
        const double instantPrevu = (k + 1) * static_cast<double>(dureeSegmentMs);
        const double budget = instantPrevu - t;
        double duree = 0.0;
        vitesses[k] = 1;
        if (d != 0) {
            /* La trajectoire elle-même dépasse la vitesse limite : refus */
            if (d * 60000.0 / (impulsionsParTour * static_cast<double>(dureeSegmentMs)) > vitesseLimite) {
                return -1.0;
            }
            /* Plus petite vitesse entière dont le déplacement (rampes comprises) tient dans ce
               qui reste du créneau ; sinon la plus rapide possible, et le moteur prend du retard
               (le segment suivant le rattrape s'il peut). Jamais un refus : un retard d'un
               segment précédent ne doit pas faire refuser tout le mouvement. */
            long meilleure = 1;
            double meilleureDuree = 1e12;
            for (long v = 1; v <= vitesseLimite; ++v) {
                const double dv = dureeProfil(d, static_cast<uint16_t>(v), rampeMs, impulsionsParTour, rampeJusqua1000Rpm);
                if (dv <= budget) {
                    meilleure = v;
                    meilleureDuree = dv;
                    break;
                }
                if (dv < meilleureDuree) {
                    meilleure = v;
                    meilleureDuree = dv;
                }
            }
            vitesses[k] = static_cast<uint16_t>(meilleure);
            duree = meilleureDuree;
        }
        finsMs[k] = t + duree;
        /* Attente jusqu'à l'instant prévu (rien après le dernier segment) */
        const double reste = instantPrevu - finsMs[k];
        attentes[k] = (k + 1 < nbSegments && reste > 0.0) ? static_cast<uint32_t>(reste) : 0;
        t = finsMs[k] + attentes[k];
        retardMax = max(retardMax, t - instantPrevu);
    }
    return retardMax;
}

double tempsMinTrapeze(double d, double vMax, double aMax)
{
    if (d <= 0.0) {
        return 0.0;
    }
    if (vMax * vMax / aMax > d) {
        return 2.0 * sqrt(d / aMax);                // triangle : vMax n'est pas atteinte
    }
    return d / vMax + vMax / aMax;                  // accélération, vitesse constante, décélération
}

double vitesseCroisiere(double d, double T, double a)
{
    double discriminant = (a * T) * (a * T) - 4.0 * a * d;   // racine de v² - aTv + ad = 0
    if (discriminant < 0.0) {
        discriminant = 0.0;
    }
    return (a * T - sqrt(discriminant)) / 2.0;
}

double profilTrapeze(double t, double d, double T, double a)
{
    if (d <= 0.0 || T <= 0.0) {
        return 0.0;
    }
    t = constrain(t, 0.0, T);
    const double v = vitesseCroisiere(d, T, a);
    const double tAcc = v / a;
    if (t < tAcc) {
        return 0.5 * a * t * t;                                   // accélération
    }
    if (t <= T - tAcc) {
        return 0.5 * a * tAcc * tAcc + v * (t - tAcc);            // vitesse constante
    }
    return d - 0.5 * a * (T - t) * (T - t);                       // décélération
}

bool memeTour(int32_t a, int32_t b, int32_t impulsionsParTour)
{
    const double n = impulsionsParTour;
    return floor(a / n) == floor(b / n);
}

int32_t impulsionsDepuisAngle(double angleDeg, int32_t zeroImpulsions, int8_t sens, int32_t impulsionsParTour)
{
    return zeroImpulsions + sens * static_cast<int32_t>(lround(angleDeg * impulsionsParTour / 360.0));
}

double angleDepuisImpulsions(int32_t impulsions, int32_t zeroImpulsions, int8_t sens, int32_t impulsionsParTour)
{
    return sens * (impulsions - zeroImpulsions) * 360.0 / impulsionsParTour;
}

void finsDeSegments(const int32_t positions[], size_t nbPoints, size_t n, size_t i,
                    int32_t fins[A6RS_MAX_SEGMENTS])
{
    for (uint8_t k = 0; k < A6RS_MAX_SEGMENTS; ++k) {
        const double t = (k + 1) * (nbPoints - 1) / static_cast<double>(A6RS_MAX_SEGMENTS);  // en points
        const size_t p = static_cast<size_t>(t);
        if (p >= nbPoints - 1) {
            fins[k] = positions[(nbPoints - 1) * n + i];
        } else {
            const double a = positions[p * n + i];
            const double b = positions[(p + 1) * n + i];
            fins[k] = static_cast<int32_t>(lround(a + (t - p) * (b - a)));
        }
    }
}

double vitesseMaxRpm(const int32_t positions[], size_t nbPoints, size_t n, size_t i, double pasMs,
                     int32_t impulsionsParTour)
{
    if (nbPoints < 2 || !(pasMs > 0.0) || impulsionsParTour <= 0) {
        return 0.0;
    }
    const size_t fenetre = max(static_cast<size_t>(1), (nbPoints - 1) / 8);
    double maxi = 0.0;                                            // impulsions/ms
    for (size_t p = 0; p + fenetre < nbPoints; ++p) {
        const double d = fabs(static_cast<double>(positions[(p + fenetre) * n + i]) - positions[p * n + i]);
        maxi = max(maxi, d / (fenetre * pasMs));
    }
    return maxi * 60000.0 / impulsionsParTour;
}

bool preparerMouvement(TypeMouvement type, const int32_t positions[], size_t nbPoints, size_t n, double pasMs,
                       const int32_t impulsionsParTour[], uint16_t vitesseLimiteRpm, A6RSMouvement &m)
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS || nbPoints < 2 || !(pasMs > 0.0)) {
        return false;
    }
    m.type = type;
    m.n = n;
    m.dureeMs = (nbPoints - 1) * pasMs;
    m.ecartMaxMs = 0.0;
    m.erreurMaxDeg = 0.0;
    m.dureeSegmentMs = 0;
    for (size_t i = 0; i < n; ++i) {
        m.depart[i] = positions[i];
        m.cibles[i] = positions[(nbPoints - 1) * n + i];
    }
    if (type == TypeMouvement::JOINT) {
        for (size_t i = 0; i < n; ++i) {
            m.vitessesRpm[i] = vitesseMaxRpm(positions, nbPoints, n, i, pasMs, impulsionsParTour[i]);
        }
    }
    /* 16 segments qui suivent la trajectoire : LINEAIRE, et JOINT exécuté en segments (voir
       A6RS::jointEnSegments). Un JOINT trop court pour 16 segments reste un trapèze. */
    const long dureeSegment = lround(m.dureeMs / A6RS_MAX_SEGMENTS);
    if (dureeSegment < 1) {
        return type == TypeMouvement::JOINT;
    }
    m.dureeSegmentMs = static_cast<uint32_t>(dureeSegment);
    for (size_t i = 0; i < n; ++i) {
        finsDeSegments(positions, nbPoints, n, i, m.fins[i]);
        /* Mêmes calculs que lancerSegments(), depuis le départ de la trajectoire */
        int32_t points[A6RS_MAX_SEGMENTS + 1];
        int32_t deplacements[A6RS_MAX_SEGMENTS];
        uint16_t vitesses[A6RS_MAX_SEGMENTS];
        double finsMs[A6RS_MAX_SEGMENTS];
        points[0] = m.depart[i];
        for (uint8_t k = 0; k < A6RS_MAX_SEGMENTS; ++k) {
            points[k + 1] = m.fins[i][k];
        }
        const double ecart = segments(points, A6RS_MAX_SEGMENTS, impulsionsParTour[i], m.dureeSegmentMs,
                                      vitesseLimiteRpm, deplacements, vitesses, finsMs);
        if (ecart < 0.0) {
            m.ecartMaxMs = -1.0;
            return true;
        }
        m.ecartMaxMs = max(m.ecartMaxMs, ecart);
        m.erreurMaxDeg = max(m.erreurMaxDeg, erreurSegments(points, A6RS_MAX_SEGMENTS, m.dureeSegmentMs, finsMs) * 360.0
                                                 / impulsionsParTour[i]);
    }
    return true;
}

/* Position (impulsions) à l'instant t (ms) d'un mouvement qui passe par points[0..n] aux
   instants temps[0..n] (croissants), en ligne droite entre deux : avant, points[0] ; après, points[n] */
static double positionA(const int32_t points[], const double temps[], uint8_t n, double t)
{
    if (t <= temps[0]) {
        return points[0];
    }
    for (uint8_t k = 0; k < n; ++k) {
        if (t <= temps[k + 1]) {
            const double duree = temps[k + 1] - temps[k];
            const double f = (duree > 0.0) ? (t - temps[k]) / duree : 1.0;
            return points[k] + f * (points[k + 1] - points[k]);
        }
    }
    return points[n];
}

double erreurSegments(const int32_t points[], uint8_t nbSegments, uint32_t dureeSegmentMs, const double finsMs[])
{
    double prevus[A6RS_MAX_SEGMENTS + 1];       // instants voulus : un segment toutes les dureeSegmentMs
    double reels[A6RS_MAX_SEGMENTS + 1];        // instants réels : vitesses entières (finsMs)
    prevus[0] = 0.0;
    reels[0] = 0.0;
    for (uint8_t k = 0; k < nbSegments; ++k) {
        prevus[k + 1] = (k + 1) * static_cast<double>(dureeSegmentMs);
        reels[k + 1] = finsMs[k];
    }
    /* L'écart entre deux courbes en lignes brisées est le plus grand à l'un de leurs coins */
    double erreur = 0.0;
    for (uint8_t k = 0; k <= nbSegments; ++k) {
        erreur = max(erreur, fabs(positionA(points, reels, nbSegments, prevus[k]) - points[k]));
        erreur = max(erreur, fabs(points[k] - positionA(points, prevus, nbSegments, reels[k])));
    }
    return erreur;
}

}  // namespace A6RSPlanif

/* =====================================================================================
   ROBOT : mouvements articulaires et linéaires dans un seul mode (segments), voir A6RS.h
   ===================================================================================== */

/* true dans correct si les réglages "At stop" sont déjà ceux du robot */
bool A6RS::reglageRobot(uint8_t adresse, bool &correct)
{
    const uint16_t attendu[][2] = {
        {MODE, 0},                      // C00.00 = 0 : mode position
        {SOURCE_POSITION, 1},           // C03.00 = 1 : planification interne
        {FONCTION_DI6, 19},             // C04.14 = 19 : DI6 = départ
        {PLAN_MODE, modeSegments()},    // C11.00 = 4 : segments enchaînés (0 : avec attente)
        {PLAN_TYPE, 1},                 // C11.01 = 1 : relatif
        {PLAN_PREMIER, 1},              // C11.03 = 1
        {PLAN_DERNIER, A6RS_MAX_SEGMENTS},  // C11.04 = 16
        {PLAN_REPRISE, 1},              // C11.05 = 1 : chaque départ reprend au segment 1
    };
    correct = true;
    for (const auto &parametre : attendu) {
        uint16_t valeur;
        if (!lire16(adresse, parametre[0], valeur)) {
            return echec(adresse, "lecture des réglages (C00.00, C03.00, C04.14, C11.00 à C11.05) impossible");
        }
        correct = correct && valeur == parametre[1];
    }
    return true;
}

/* Variateur réglé par preparerRobot() (3 lectures, avant chaque mouvement) */
bool A6RS::verifierRobot(uint8_t adresse)
{
    uint16_t mode, type, dernier;
    if (!(lire16(adresse, PLAN_MODE, mode) && lire16(adresse, PLAN_TYPE, type)
          && lire16(adresse, PLAN_DERNIER, dernier))) {
        return echec(adresse, "lecture de C11.00, C11.01 et C11.04 impossible");
    }
    if (mode != modeSegments() || type != 1 || dernier != A6RS_MAX_SEGMENTS) {
        return echec(adresse, "variateur pas préparé pour le robot : appeler preparerRobot()");
    }
    return true;
}

bool A6RS::relacherDI6(A6RSSuivi &suivi)
{
    bool ok = true;
    for (size_t i = 0; i < suivi.n; ++i) {
        if (!ecrireDemarrage(suivi.adresses[i], false)) {
            ok = false;
        }
    }
    return ok;
}

bool A6RS::preparerRobot(const uint8_t adresses[], size_t n, uint32_t rampeSegmentMs, bool autoriserCoupure)
{
    if (n == 0 || n > A6RS_MAX_VARIATEURS || rampeSegmentMs > 65535) {
        return echec(0, "nombre de variateurs (1 à 8) ou rampe (65535 ms au plus) invalide");
    }
    rampeRobotMs = rampeSegmentMs;
    for (size_t i = 0; i < n; ++i) {
        const uint8_t a = adresses[i];
        bool motBasPremier, correct;
        uint16_t etat;
        if (!(ordreMots(a, motBasPremier) && reglageRobot(a, correct) && lireEtat(a, etat)
              && ecrireDemarrage(a, false))) {
            return false;
        }
        /* Réglage "At stop" à changer : impossible sans couper le couple de ce moteur. Un
           moteur coupé (variateur rallumé) est réglé ; un moteur SOUS COUPLE n'est jamais
           coupé sans autorisation : son bras retomberait. */
        if (!correct) {
            if (etat == 2 && !autoriserCoupure) {
                return echec(a, "variateur sous couple mais mal réglé : le régler couperait le couple "
                                "(bras qui retombe). Tenir le bras, puis preparerRobot(..., true)");
            }
            if (!configurer(a, ModePlanif::SEGMENTS, A6RS_MAX_SEGMENTS, rampeSegmentMs)) {
                return false;
            }
        }
        /* 16 groupes à 0 : un groupe jamais écrit vaut 10000 impulsions (un tour) à 100 tr/min */
        for (uint8_t k = 0; k < A6RS_MAX_SEGMENTS; ++k) {
            if (!(ecrire32(a, registreSegment(k), 0, motBasPremier)
                  && ecrire16(a, registreSegment(k) + 2, 1)
                  && ecrire32(a, registreSegment(k) + 4, rampeSegmentMs, motBasPremier)
                  && ecrire32(a, registreSegment(k) + 6, rampeSegmentMs, motBasPremier))) {
                return echec(a, "écriture des 16 segments refusée");
            }
        }
    }
    /* S-ON de tous (déjà actif : sans effet). Si un variateur ne passe pas en marche (défaut),
       les AUTRES RESTENT SOUS COUPLE : contrairement à activerTous(), rien n'est coupé. */
    for (size_t i = 0; i < n; ++i) {
        if (!ecrire16(adresses[i], SERVO_ON, 1)) {
            return echec(adresses[i], "S-ON refusé");
        }
    }
    const uint32_t debut = millis();
    while (!tousEnMarche(adresses, n)) {
        if (millis() - debut > 1000) {
            return false;                      // erreur déjà notée par tousEnMarche()
        }
        delay(50);
    }
    return true;
}

bool A6RS::lancerArticulaire(const uint8_t adresses[], size_t n, const int32_t cibles[], double dureeMs,
                             const double vitessesSouhaiteesRpm[], A6RSSuivi &suivi)
{
    suivi.etat = EtatMouvement::AUCUN;
    if (n == 0 || n > A6RS_MAX_VARIATEURS || !(dureeMs > 0.0)) {
        return echec(0, "nombre de variateurs (1 à 8) ou durée invalide");
    }
    if (!tousEnMarche(adresses, n)) {
        return false;
    }
    int32_t departs[A6RS_MAX_VARIATEURS] = {};
    uint16_t v[A6RS_MAX_VARIATEURS] = {};
    uint32_t r[A6RS_MAX_VARIATEURS] = {};
    bool bouge[A6RS_MAX_VARIATEURS] = {};
    for (size_t i = 0; i < n; ++i) {
        int32_t pas;
        if (!(verifierRobot(adresses[i]) && lirePosition(adresses[i], departs[i])
              && lireImpulsionsParTour(adresses[i], pas))) {
            return false;
        }
        if (!A6RSPlanif::memeTour(departs[i], cibles[i], pas)) {
            return echec(adresses[i], "le mouvement passerait par le 0 du codeur (C00.07 = 3)");
        }
        const int32_t d = abs(cibles[i] - departs[i]);
        bouge[i] = d != 0;
        if (bouge[i] && !A6RSPlanif::vitesseEtRampe(d, dureeMs, vitessesSouhaiteesRpm[i], pas, vitesseLimiteRpm,
                                                    rampeJusqua1000Rpm, v[i], r[i])) {
            return echec(adresses[i], "vitesse nécessaire supérieure à vitesseLimiteRpm");
        }
    }
    /* Segment 1 : tout le trapèze ; segments 2 à 16 vides (une ligne droite les a remplis) */
    for (size_t i = 0; i < n; ++i) {
        if (!bouge[i]) {
            continue;
        }
        bool motBasPremier;
        if (!ordreMots(adresses[i], motBasPremier)) {
            return false;
        }
        if (!(ecrireSegment(adresses[i], 0, cibles[i] - departs[i], v[i])
              && ecrire32(adresses[i], ACCELERATION, r[i], motBasPremier)
              && ecrire32(adresses[i], DECELERATION, r[i], motBasPremier))) {
            return echec(adresses[i], "écriture du segment 1 refusée");
        }
        for (uint8_t k = 1; k < A6RS_MAX_SEGMENTS; ++k) {
            if (!ecrireSegment(adresses[i], k, 0, 1)) {
                return false;
            }
        }
    }
    suivi.n = n;
    suivi.dureePrevueMs = dureeMs;
    suivi.limiteMs = static_cast<uint32_t>(dureeMs) + delaiArriveeMs;
    for (size_t i = 0; i < n; ++i) {
        suivi.adresses[i] = adresses[i];
        suivi.cibles[i] = bouge[i] ? cibles[i] : departs[i];
        suivi.pasAvantMs[i] = 0.0;               // un trapèze ne repasse jamais par sa cible
        suivi.arriveeMs[i] = bouge[i] ? -1.0 : 0.0;
    }
    /* Départs l'un juste après l'autre ; DI6 RESTE active (mode segments) */
    suivi.debutUs = micros();
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {
        suivi.departUs[i] = micros();
        if (ok && bouge[i]) {
            ok = ecrireDemarrage(adresses[i], true);
        }
    }
    if (!ok) {
        const char *cause = erreur;
        const uint8_t fautif = adresseEnErreur;
        relacherDI6(suivi);
        return echec(fautif, cause);
    }
    suivi.etat = EtatMouvement::EN_COURS;
    return true;
}

bool A6RS::lancerLineaire(const uint8_t adresses[], size_t n, const int32_t fins[][A6RS_MAX_SEGMENTS],
                          uint32_t dureeSegmentMs, A6RSSuivi &suivi)
{
    suivi.etat = EtatMouvement::AUCUN;
    if (n == 0 || n > A6RS_MAX_VARIATEURS) {
        return echec(0, "nombre de variateurs invalide (1 à 8)");
    }
    /* Rampes du segment 1 : un mouvement articulaire les a changées */
    for (size_t i = 0; i < n; ++i) {
        bool motBasPremier;
        if (!(verifierRobot(adresses[i]) && ordreMots(adresses[i], motBasPremier))) {
            return false;
        }
        if (!(ecrire32(adresses[i], ACCELERATION, rampeRobotMs, motBasPremier)
              && ecrire32(adresses[i], DECELERATION, rampeRobotMs, motBasPremier))) {
            return echec(adresses[i], "écriture des rampes du segment 1 refusée");
        }
    }
    uint32_t departUs[A6RS_MAX_VARIATEURS];
    double debutDernierMs[A6RS_MAX_VARIATEURS];
    const uint32_t debutUs = micros();
    if (!lancerSegments(adresses, n, fins, A6RS_MAX_SEGMENTS, dureeSegmentMs, departUs, debutDernierMs)) {
        return false;
    }
    suivi.n = n;
    suivi.debutUs = debutUs;
    suivi.dureePrevueMs = static_cast<double>(A6RS_MAX_SEGMENTS) * dureeSegmentMs;
    suivi.limiteMs = A6RS_MAX_SEGMENTS * dureeSegmentMs + delaiArriveeMs;
    for (size_t i = 0; i < n; ++i) {
        suivi.adresses[i] = adresses[i];
        suivi.cibles[i] = fins[i][A6RS_MAX_SEGMENTS - 1];
        suivi.departUs[i] = departUs[i];
        suivi.pasAvantMs[i] = debutDernierMs[i];  // peut passer près de sa fin avant la fin
        suivi.arriveeMs[i] = -1.0;
    }
    suivi.etat = EtatMouvement::EN_COURS;
    return true;
}

bool A6RS::lancerTrajectoire(const uint8_t adresses[], size_t n, TypeMouvement type, const int32_t positions[],
                             size_t nbPoints, double pasMs, A6RSSuivi &suivi)
{
    suivi.etat = EtatMouvement::AUCUN;
    if (n == 0 || n > A6RS_MAX_VARIATEURS || nbPoints < 2 || !(pasMs > 0.0)) {
        return echec(0, "trajectoire invalide (1 à 8 moteurs, 2 points au moins, pas > 0)");
    }
    int32_t pas[A6RS_MAX_VARIATEURS];
    for (size_t i = 0; i < n; ++i) {
        if (!lireImpulsionsParTour(adresses[i], pas[i])) {
            return false;
        }
    }
    A6RSMouvement mouvement;
    if (!A6RSPlanif::preparerMouvement(type, positions, nbPoints, n, pasMs, pas, vitesseLimiteRpm, mouvement)) {
        return echec(0, "trajectoire trop courte (16 ms au moins)");
    }
    return lancerMouvement(adresses, n, mouvement, suivi);
}

bool A6RS::lancerMouvement(const uint8_t adresses[], size_t n, const A6RSMouvement &mouvement, A6RSSuivi &suivi)
{
    suivi.etat = EtatMouvement::AUCUN;
    if (n == 0 || n > A6RS_MAX_VARIATEURS || n != mouvement.n) {
        return echec(0, "mouvement préparé pour un autre nombre de moteurs");
    }
    /* Sécurité : le mouvement doit partir de là où sont les moteurs (sinon le segment 1
       d'une ligne droite ferait un saut rapide) */
    int32_t actuelles[A6RS_MAX_VARIATEURS];
    if (!lirePositions(adresses, n, actuelles)) {
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        if (abs(actuelles[i] - mouvement.depart[i]) > ecartDepartMax) {
            return echec(adresses[i], "le robot n'est pas au point de départ de la trajectoire");
        }
    }
    if (mouvement.type == TypeMouvement::JOINT && (!jointEnSegments || mouvement.dureeSegmentMs == 0)) {
        return lancerArticulaire(adresses, n, mouvement.cibles, mouvement.dureeMs, mouvement.vitessesRpm, suivi);
    }
    return lancerLineaire(adresses, n, mouvement.fins, mouvement.dureeSegmentMs, suivi);
}

EtatMouvement A6RS::suivreMouvement(A6RSSuivi &suivi)
{
    if (suivi.etat == EtatMouvement::EN_COURS) {
        bool tousArrives = true;
        for (size_t i = 0; i < suivi.n; ++i) {
            if (suivi.arriveeMs[i] >= 0.0) {
                continue;
            }
            const double ecouleMs = (micros() - suivi.departUs[i]) / 1000.0;
            if (ecouleMs >= suivi.pasAvantMs[i]) {
                int32_t position;
                if (!lirePosition(suivi.adresses[i], position)) {
                    const char *cause = erreur;
                    relacherDI6(suivi);
                    echec(suivi.adresses[i], cause);
                    suivi.etat = EtatMouvement::ERREUR;
                    return suivi.etat;
                }
                if (abs(position - suivi.cibles[i]) <= toleranceArrivee) {
                    suivi.arriveeMs[i] = ecouleMs;
                    continue;
                }
            }
            tousArrives = false;
        }
        if (tousArrives) {
            suivi.finUs = micros();
            suivi.etat = EtatMouvement::FINITION;
        } else if (micros() - suivi.debutUs > suivi.limiteMs * 1000ULL) {
            uint8_t fautif = 0;
            for (size_t i = 0; i < suivi.n && fautif == 0; ++i) {
                if (suivi.arriveeMs[i] < 0.0) {
                    fautif = suivi.adresses[i];
                }
            }
            relacherDI6(suivi);
            echec(fautif, "moteur pas arrivé à temps");
            suivi.etat = EtatMouvement::ERREUR;
        }
    }
    if (suivi.etat == EtatMouvement::FINITION && micros() - suivi.finUs >= finitionMs * 1000ULL) {
        suivi.etat = relacherDI6(suivi) ? EtatMouvement::TERMINE : EtatMouvement::ERREUR;
    }
    return suivi.etat;
}

bool A6RS::attendreFin(A6RSSuivi &suivi)
{
    EtatMouvement etat = suivreMouvement(suivi);
    while (etat == EtatMouvement::EN_COURS || etat == EtatMouvement::FINITION) {
        etat = suivreMouvement(suivi);
    }
    return etat == EtatMouvement::TERMINE;
}

bool A6RS::arreterMouvement(A6RSSuivi &suivi)
{
    if (suivi.etat != EtatMouvement::EN_COURS && suivi.etat != EtatMouvement::FINITION) {
        return true;
    }
    const bool ok = relacherDI6(suivi);
    suivi.etat = EtatMouvement::ARRETE;
    return ok || echec(0, "DI6 pas relâchée : couper les variateurs");
}
