/*
 * test_inertie.cpp : réglage de l'inertie d'UN moteur (bras monté), sur M5Stack
 *
 * Le moteur fait des allers-retours de AMPLITUDE_DEG entre sa position de départ et
 * départ + AMPLITUDE_DEG. Pendant ce temps, on change au panneau du variateur :
 *   C00.06 : rapport d'inertie de charge, en % (inertie de la charge / inertie du
 *            moteur x 100). 0 à 12000, 100 par défaut. Modifiable pendant que le
 *            moteur tourne, effet immédiat.
 * Après chaque mouvement, une ligne :
 *   C00.06 | durée jusqu'à l'arrivée | écart de suivi max | dépassement | couple max
 *     écart de suivi (U40.10) : retard du moteur sur sa consigne, en unités du codeur ;
 *       à comparer d'une valeur de C00.06 à l'autre (plus petit = mieux)
 *     dépassement : de combien le moteur passe la cible avant de revenir (°)
 *     couple max (U40.03) : en % du couple nominal du moteur
 *
 * Comment régler :
 *   1. Partez de 100. Doublez : 200, 400, 800, 1600... en lisant les lignes et en
 *      écoutant le moteur.
 *   2. Tant que l'écart de suivi et le dépassement diminuent et que le mouvement reste
 *      fluide, continuez.
 *   3. Si le moteur siffle, grogne ou vibre (même à l'arrêt) : c'est trop. Revenez à la
 *      valeur précédente, puis essayez entre les deux.
 *   4. Gardez la meilleure valeur réglée AU PANNEAU (elle y est sauvegardée).
 *   5. Ensuite seulement, si le bras reste mou : rigidité C00.05 (12 par défaut), +1 à
 *      la fois, avec les mêmes signes d'excès.
 * NE PAS lancer l'identification automatique de l'inertie (F30.10) bras monté : elle fait
 * faire au moteur 2 tours aller-retour à 500 tr/min. Même chose pour celle du frottement
 * (F30.14).
 *
 * Commandes (moniteur série) :
 *   go     : allers-retours en continu (met le moteur sous couple si besoin)
 *   s      : arrêt après le mouvement en cours (le moteur reste sous couple)
 *   i 400  : C00.06 = 400 % par Modbus (provisoire : perdu à l'extinction du variateur)
 *   Entrée : position et réglages actuels (C00.04, C00.05, C00.06)
 *   off    : coupe le moteur (S-OFF) : LE BRAS RETOMBE, tenez-le
 * Au démarrage, le programme NE coupe PAS le moteur : s'il tenait le bras, il le tient
 * toujours (téléverser le programme ou ouvrir le moniteur peut redémarrer le M5Stack).
 *
 * Sécurité : bras libre de tourner de AMPLITUDE_DEG dans le sens choisi, main sur
 * l'alimentation du variateur. Le bras est mis à sa position de départ à la main,
 * moteur coupé (off), avant go.
 *
 * Câblage : comme test_rs485_simple.cpp (M5Stack : G17 <- RO, G26 -> DI, G16 -> DE et RE).
 * Réglages au panneau : C0A.00 = adresse 1 ou 2 (celle qui répond dans m5_rs485), C0A.01 = 7,
 * C0A.02 = 0, C0A.05 = 0, C0A.06 = 0.
 * Lancement : PlatformIO > PROJECT TASKS > m5_inertie > Upload and Monitor.
 */

#include <Arduino.h>

/* ============================ RÉGLAGES ============================ */

constexpr uint8_t ADRESSE = 1;                // C0A.00 du variateur : 1 ou 2 (celle qui répond dans m5_rs485)
constexpr uint32_t DEBIT = 115200;            // C0A.01 = 7

constexpr double AMPLITUDE_DEG = -90.0;        // aller-retour entre départ et départ + 90° (négatif : autre sens)
constexpr uint16_t VITESSE_RPM = 10;          // 10 tr/min = 60 °/s
constexpr uint32_t RAMPE_MS = 200;            // rampes d'accélération et de décélération
constexpr uint32_t PAUSE_MS = 500;            // arrêt entre deux mouvements
constexpr int32_t TOLERANCE_PAS = 10;         // "arrivé" à moins de 10 pas (0,36°) de la cible
constexpr uint32_t OBSERVATION_MS = 400;      // après l'arrivée : mesure du dépassement

constexpr int PIN_RO = 17;                    // G17 <- RO (réception)
constexpr int PIN_DI = 26;                    // G26 -> DI (émission ; pas G3 : liaison USB)
constexpr int PIN_DE = 16;                    // G16 -> DE
constexpr int PIN_RE = 16;                    // G16 -> RE aussi (pas G1 : liaison USB)
constexpr uint32_t ATTENTE_REPONSE_MS = 100;  // temps laissé au variateur pour répondre
HardwareSerial &rs485 = Serial2;

/* ================================================================== */

static_assert(AMPLITUDE_DEG >= -90.0 && AMPLITUDE_DEG <= 90.0, "amplitude limitée à 90° pour un bras");
static_assert(VITESSE_RPM >= 1 && VITESSE_RPM <= 30, "vitesse limitée à 30 tr/min pour ce test");

int32_t pasParTour = 10000;                   // C00.02, relu à la configuration
int32_t posA = 0;                             // position de départ (pas)
int32_t posB = 0;                             // départ + amplitude (pas)
bool enCycle = false;                         // allers-retours en cours
bool versB = true;                            // prochain mouvement : vers B

/* ---------------------- Modbus RTU (comme les tests du Teensy) ---------------------- */

/* CRC16 Modbus (polynôme 0xA001) */
uint16_t crc16(const uint8_t *octets, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= octets[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

uint8_t haut(uint16_t mot) { return mot >> 8; }
uint8_t bas(uint16_t mot) { return mot & 0xFF; }

/* true : la carte parle (DE = 1, RE = 1) ; false : elle écoute (DE = 0, RE = 0) */
void prendreLigne(bool parler)
{
    digitalWrite(PIN_DE, parler ? HIGH : LOW);
    digitalWrite(PIN_RE, parler ? HIGH : LOW);
}

/* Envoie la requête (req[0] = adresse, les 2 derniers octets reçoivent le CRC) et lit la
   réponse de lenRep octets. true si elle est complète, valide et pas un refus. */
bool transaction(uint8_t *req, size_t lenReq, uint8_t *rep, size_t lenRep)
{
    uint16_t crc = crc16(req, lenReq - 2);
    req[lenReq - 2] = bas(crc);
    req[lenReq - 1] = haut(crc);

    delay(2);                                 // silence entre deux trames (> 1,75 ms)
    while (rs485.available() > 0) {
        rs485.read();
    }
    prendreLigne(true);
    rs485.write(req, lenReq);
    rs485.flush();                            // attend que le dernier octet soit parti
    prendreLigne(false);

    size_t n = 0;
    uint32_t debut = millis();
    while (n < lenRep && millis() - debut < ATTENTE_REPONSE_MS) {
        if (rs485.available() > 0) {
            rep[n++] = (uint8_t)rs485.read();
            if (n == 2 && rep[1] == (req[1] | 0x80)) {
                lenRep = 5;                   // réponse d'erreur : adresse, code, erreur, CRC
            }
        }
    }
    if (n < lenRep) {
        Serial.printf("   ERREUR variateur %u : pas de réponse (registre 0x%02X%02X)\n", req[0], req[2], req[3]);
        return false;
    }
    if (rep[0] != req[0] || crc16(rep, lenRep - 2) != (uint16_t)(rep[lenRep - 2] | (rep[lenRep - 1] << 8))) {
        Serial.printf("   ERREUR variateur %u : réponse abîmée (registre 0x%02X%02X)\n", req[0], req[2], req[3]);
        return false;
    }
    if (rep[1] & 0x80) {
        Serial.printf("   ERREUR variateur %u : refusé, code %u (registre 0x%02X%02X)\n", req[0], rep[2],
                      req[2], req[3]);
        return false;
    }
    return true;
}

bool ecrire16(uint16_t reg, uint16_t valeur)
{
    uint8_t req[8] = {ADRESSE, 0x06, haut(reg), bas(reg), haut(valeur), bas(valeur), 0, 0};
    uint8_t rep[8];
    return transaction(req, sizeof(req), rep, sizeof(rep));
}

/* 32 bits : 2 registres, mot bas d'abord (C0A.06 = 0) */
bool ecrire32(uint16_t reg, int32_t valeur)
{
    uint16_t motBas = (uint32_t)valeur & 0xFFFF;
    uint16_t motHaut = (uint32_t)valeur >> 16;
    uint8_t req[13] = {ADRESSE, 0x10, haut(reg), bas(reg), 0x00, 0x02, 0x04,
                       haut(motBas), bas(motBas), haut(motHaut), bas(motHaut), 0, 0};
    uint8_t rep[8];
    return transaction(req, sizeof(req), rep, sizeof(rep));
}

bool lire16(uint16_t reg, uint16_t &valeur)
{
    uint8_t req[8] = {ADRESSE, 0x03, haut(reg), bas(reg), 0x00, 0x01, 0, 0};
    uint8_t rep[7];
    if (!transaction(req, sizeof(req), rep, sizeof(rep))) {
        return false;
    }
    valeur = (uint16_t)((rep[3] << 8) | rep[4]);
    return true;
}

bool lire32(uint16_t reg, int32_t &valeur)
{
    uint8_t req[8] = {ADRESSE, 0x03, haut(reg), bas(reg), 0x00, 0x02, 0, 0};
    uint8_t rep[9];
    if (!transaction(req, sizeof(req), rep, sizeof(rep))) {
        return false;
    }
    uint32_t motBas = (uint32_t)((rep[3] << 8) | rep[4]);
    uint32_t motHaut = (uint32_t)((rep[5] << 8) | rep[6]);
    valeur = (int32_t)((motHaut << 16) | motBas);
    return true;
}

/* ------------------------- Moteur ------------------------- */

/* U41.0A : 0 pas prêt, 1 prêt (coupé), 2 en marche (sous couple), 3 défaut */
bool enMarche()
{
    uint16_t etat = 0;
    return lire16(0x410A, etat) && etat == 2;
}

void couper()
{
    enCycle = false;
    Serial.println("Coupure (S-OFF) : le bras n'est plus tenu.");
    if (!ecrire16(0x0411, 0)) {               // C04.11 = 0 : DI5 (S-ON) inactive
        Serial.println("   COUPURE NON CONFIRMÉE : coupez l'alimentation du variateur !");
    }
}

/* Moteur configuré (mode position, planification PP absolue, départ sur DI6) et sous
   couple. Ne coupe le couple que si la configuration doit changer (prévient avant). */
bool preparerMoteur()
{
    uint16_t stockage = 1, ordreMots = 1;
    if (!(lire16(0x0A05, stockage) && lire16(0x0A06, ordreMots))) {
        return false;
    }
    if (stockage != 0 || ordreMots != 0) {
        Serial.printf("Réglez au panneau C0A.05 = 0 (lu : %u) et C0A.06 = 0 (lu : %u).\n", stockage, ordreMots);
        return false;
    }
    /* Configuration attendue : C00.00 = 0, C03.00 = 1, C11.00 = 3, C11.01 = 0, C04.14 = 19 */
    const uint16_t config[][2] = {{0x0000, 0}, {0x0300, 1}, {0x1100, 3}, {0x1101, 0}, {0x0414, 19}};
    bool configOk = true;
    for (const auto &p : config) {
        uint16_t valeur = 0xFFFF;
        if (!lire16(p[0], valeur)) {
            return false;
        }
        configOk = configOk && valeur == p[1];
    }
    const bool tenu = enMarche();
    if (!configOk) {
        if (tenu) {
            Serial.println("Configuration du variateur : le couple est coupé un instant, TENEZ LE BRAS.");
            delay(2000);
        }
        if (!(ecrire16(0x0411, 0) && ecrire16(0x0415, 0))) {   // S-OFF, DI6 au repos
            return false;
        }
        delay(100);
        for (const auto &p : config) {
            if (!ecrire16(p[0], p[1])) {
                return false;
            }
        }
    }
    if (!(lire32(0x0002, pasParTour) && pasParTour > 0)) {    // C00.02 : pas par tour
        Serial.println("C00.02 illisible ou nul.");
        return false;
    }
    if (!(ecrire16(0x1108, VITESSE_RPM)                       // C11.08 : vitesse (tr/min)
          && ecrire32(0x110A, (int32_t)RAMPE_MS)              // C11.0A : rampe d'accélération (ms)
          && ecrire32(0x110C, (int32_t)RAMPE_MS))) {          // C11.0C : rampe de décélération (ms)
        return false;
    }
    if (tenu && configOk) {
        return true;
    }
    if (!ecrire16(0x0411, 1)) {               // C04.11 = 1 : S-ON
        return false;
    }
    const uint32_t debut = millis();
    while (millis() - debut < 1000) {
        delay(50);
        if (enMarche()) {
            return true;
        }
    }
    Serial.println("Le moteur ne passe pas sous couple (défaut ? voir l'afficheur du variateur).");
    couper();
    return false;
}

void afficherReglages()
{
    int32_t position = 0;
    uint16_t mode = 0, rigidite = 0, inertie = 0, etat = 0;
    if (lire32(0x4016, position) && lire16(0x0004, mode) && lire16(0x0005, rigidite)
        && lire16(0x0006, inertie) && lire16(0x410A, etat)) {
        Serial.printf("Position %ld pas (%.2f°), moteur %s\n", (long)position, position * 360.0 / pasParTour,
                      etat == 2 ? "SOUS COUPLE" : (etat == 3 ? "EN DÉFAUT" : "coupé"));
        Serial.printf("C00.04 (mode de réglage) = %u   C00.05 (rigidité) = %u   C00.06 (inertie) = %u %%\n",
                      mode, rigidite, inertie);
    }
}

/* Un mouvement de depart à cible (pas), avec mesures ; false en cas d'erreur Modbus */
bool bouger(int32_t depart, int32_t cible)
{
    uint16_t inertie = 0;
    if (!(lire16(0x0006, inertie) && ecrire32(0x1106, cible))) {   // C00.06 ; C11.06 : cible absolue
        return false;
    }
    const double vitesse = VITESSE_RPM * (double)pasParTour / 60000.0;        // pas/ms
    const uint32_t limiteMs = (uint32_t)(abs(cible - depart) / vitesse) + RAMPE_MS + 3000;
    const int32_t sens = (cible > depart) ? 1 : -1;

    const uint32_t t0 = millis();
    const bool parti = ecrire16(0x0415, 1);   // C04.15 = 1 : front sur DI6 -> départ
    delay(10);
    ecrire16(0x0415, 0);
    if (!parti) {
        return false;
    }

    int32_t suiviMax = 0;                     // U40.10, unités du codeur
    int32_t depassement = 0;                  // pas au-delà de la cible
    int16_t coupleMax = 0;                    // U40.03, 0,1 % du couple nominal
    int32_t arriveeMs = -1;
    while (true) {
        int32_t position = 0, ecart = 0;
        uint16_t couple = 0;
        if (!(lire32(0x4016, position) && lire32(0x4010, ecart) && lire16(0x4003, couple))) {
            return false;
        }
        const uint32_t t = millis() - t0;
        suiviMax = max(suiviMax, (int32_t)abs(ecart));
        coupleMax = max(coupleMax, (int16_t)abs((int16_t)couple));
        depassement = max(depassement, sens * (position - cible));
        if (arriveeMs < 0 && abs(position - cible) <= TOLERANCE_PAS) {
            arriveeMs = (int32_t)t;
        }
        if ((arriveeMs >= 0 && t >= (uint32_t)arriveeMs + OBSERVATION_MS) || t > limiteMs) {
            break;
        }
    }
    if (arriveeMs < 0) {
        Serial.printf("  C00.06 = %5u %% | PAS ARRIVÉ en %lu ms\n", inertie, (unsigned long)limiteMs);
    } else {
        Serial.printf("  C00.06 = %5u %% | arrivée %5ld ms | suivi max %7ld | dépassement %5.2f° | "
                      "couple max %5.1f %%\n",
                      inertie, (long)arriveeMs, (long)suiviMax, depassement * 360.0 / pasParTour, coupleMax / 10.0);
    }
    return true;
}

/* ------------------------- Moniteur série ------------------------- */

void afficherInvite()
{
    Serial.println("\nCommandes : go, s (arrêt), i 400 (C00.06), Entrée (réglages), off (LE BRAS TOMBE)");
}

void commencer()
{
    if (!preparerMoteur() || !lire32(0x4016, posA)) {
        return;
    }
    posB = posA + (int32_t)lround(AMPLITUDE_DEG * pasParTour / 360.0);
    /* C00.07 = 3 (absolu mono-tour) : pas de passage par le 0 du codeur */
    if (floor(posA / (double)pasParTour) != floor(posB / (double)pasParTour)) {
        Serial.printf("Refusé : de %ld à %ld pas, le moteur passerait par le 0 du codeur. Tapez off, "
                      "tournez le moteur (sans le bras) ou changez le signe de AMPLITUDE_DEG.\n",
                      (long)posA, (long)posB);
        return;
    }
    Serial.printf("Allers-retours de %.0f° (%ld -> %ld pas) à %u tr/min, rampes %lu ms.\n"
                  "Changez C00.06 au panneau entre deux mouvements ; s pour arrêter.\n",
                  AMPLITUDE_DEG, (long)posA, (long)posB, VITESSE_RPM, (unsigned long)RAMPE_MS);
    enCycle = true;
    versB = true;
}

void executer(char *ligne)
{
    if (ligne[0] == '\0') {
        afficherReglages();
    } else if (strcmp(ligne, "go") == 0) {
        commencer();
    } else if (strcmp(ligne, "s") == 0) {
        enCycle = false;
        Serial.println("Arrêt (le moteur reste sous couple).");
    } else if (strcmp(ligne, "off") == 0) {
        couper();
    } else if (ligne[0] == 'i' && ligne[1] == ' ') {
        char *fin = nullptr;
        const long valeur = strtol(ligne + 2, &fin, 10);
        uint16_t stockage = 1;
        if (fin == ligne + 2 || *fin != '\0' || valeur < 0 || valeur > 12000) {
            Serial.println("Tapez i suivi d'une valeur de 0 à 12000, ex. i 400");
        } else if (!lire16(0x0A05, stockage) || stockage != 0) {
            Serial.println("C0A.05 doit valoir 0 (sinon l'écriture irait en EEPROM) : changez C00.06 au panneau.");
        } else if (ecrire16(0x0006, (uint16_t)valeur)) {
            Serial.printf("C00.06 = %ld %% (provisoire : réglez-le aussi au panneau pour le garder)\n", valeur);
        }
    } else {
        Serial.println("Commande inconnue.");
    }
    if (!enCycle) {
        afficherInvite();
    }
}

void setup()
{
    pinMode(PIN_DE, OUTPUT);
    pinMode(PIN_RE, OUTPUT);
    prendreLigne(false);                      // réception : la ligne reste libre
    Serial.begin(115200);                     // USB vers le PC
    delay(1500);                              // laisse le moniteur s'ouvrir après le redémarrage
    rs485.begin(DEBIT, SERIAL_8N1, PIN_RO, PIN_DI);
    Serial.printf("\n=== Réglage de l'inertie (C00.06), variateur %u : %.0f° à %u tr/min ===\n",
                  ADRESSE, AMPLITUDE_DEG, VITESSE_RPM);
    afficherReglages();                       // le moteur n'est PAS coupé au démarrage
    afficherInvite();
}

void loop()
{
    static char ligne[32];
    static size_t n = 0;
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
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
    if (enCycle) {
        const int32_t depart = versB ? posA : posB;
        const int32_t cible = versB ? posB : posA;
        if (!enMarche()) {
            Serial.println("Le moteur n'est plus sous couple : allers-retours arrêtés.");
            enCycle = false;
            afficherInvite();
            return;
        }
        if (!bouger(depart, cible)) {
            enCycle = false;
            afficherInvite();
            return;
        }
        versB = !versB;
        delay(PAUSE_MS);
    }
}
