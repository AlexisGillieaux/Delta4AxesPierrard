/*
 * test_jog.cpp
 *
 * Réglage d'UN bras à la fois, par petits pas lents, pour trouver sa position horizontale
 * à l'œil (niveau, équerre), puis la TENIR sous couple (S-ON).
 *   - Le couple n'est JAMAIS coupé automatiquement : ni au démarrage, ni en cas d'erreur.
 *     Seule la commande off le coupe (le bras retombe : le tenir).
 *   - Un seul moteur bouge : celui choisi avec m. Mouvements lents (VITESSE_RPM tr/min,
 *     1 tr/min = 6°/s) et limités à MAX_PAS pas par commande.
 *
 * Commandes (moniteur série, puis Entrée) :
 *   m 2          choisit le moteur 2 (adresse C0A.00), sans rien changer à son couple
 *   on           met le moteur choisi sous couple : il TIENT son bras là où il est
 *   +  ou  -     le fait tourner de PAS_DEFAUT pas (10 pas = 0,36°)
 *   +50  ou  -50 de 50 pas (1,8°) ; au plus MAX_PAS (278 pas = 10°) par commande
 *   (Entrée)     positions et états de tous les moteurs
 *   off          coupe le couple du moteur choisi (son bras RETOMBE : le tenir !)
 * "+" fait augmenter la position, "-" la fait diminuer (le sens réel du bras dépend de C00.01).
 *
 * Mouvements relatifs (+N pas) : traverser le 9999 <-> 0 du codeur n'est pas un problème
 * pour le mouvement, et l'arrivée est vérifiée "modulo un tour". À vérifier d'abord à petits
 * pas : on ne sait pas encore comment le variateur réagit à ce passage (C00.07 = 3).
 *
 * Les variateurs sont réglés comme le fait la bibliothèque (preparerRobot : mode segments,
 * C11.00 = 4, relatif) : un programme du robot reprendra ensuite les moteurs sous couple sans
 * les couper. Le réglage n'est écrit qu'à un moteur HORS couple (C11.00 à C11.05 sont "At stop").
 *
 * Câblage : le même que test_rs485 (broche 8 -> DI, broche 7 <- RO, broche 2 -> DE et RE).
 * Lancement : PlatformIO > PROJECT TASKS > test_jog > Upload and Monitor.
 */

#include <Arduino.h>
#include <ctype.h>

/* ============================ RÉGLAGES ============================ */

const uint8_t ADRESSES[] = {1, 2, 3};         // variateurs du bus (C0A.00)
constexpr uint32_t DEBIT = 115200;            // C0A.01 = 7
constexpr uint8_t PIN_DE_RE = 2;              // DE et RE du MAX3485, reliées ensemble
constexpr uint32_t ATTENTE_REPONSE_MS = 100;  // temps laissé au variateur pour répondre
constexpr int32_t PAS_DEFAUT = 10;            // "+" ou "-" seul : 10 pas = 0,36°
constexpr int32_t MAX_PAS = 278;              // au plus 278 pas = 10° par commande
constexpr uint16_t VITESSE_RPM = 1;           // 1 tr/min = 6°/s
constexpr uint32_t RAMPE_MS = 100;            // rampes d'accélération et de décélération
constexpr int32_t TOLERANCE_PAS = 3;          // "arrivé" à moins de 3 pas (0,1°)

HardwareSerialIMXRT &rs485 = Serial2;         // RX2 = broche 7, TX2 = broche 8

/* ================================================================== */

uint8_t choisi = 0;                           // adresse du moteur choisi (0 : aucun)
int32_t positionOn = 0;                       // position du moteur choisi à la commande on

/* ---------------------- Modbus RTU ---------------------- */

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

bool transaction(uint8_t *req, size_t lenReq, uint8_t *rep, size_t lenRep)
{
    uint16_t crc = crc16(req, lenReq - 2);
    req[lenReq - 2] = bas(crc);
    req[lenReq - 1] = haut(crc);

    delay(2);                                 // silence entre deux trames (> 1,75 ms)
    rs485.clear();
    digitalWrite(PIN_DE_RE, HIGH);
    rs485.write(req, lenReq);
    rs485.flush();
    digitalWrite(PIN_DE_RE, LOW);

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
        Serial.printf("   Variateur %u : pas de réponse (registre 0x%02X%02X)\n", req[0], req[2], req[3]);
        return false;
    }
    if (rep[0] != req[0] || crc16(rep, lenRep - 2) != (uint16_t)(rep[lenRep - 2] | (rep[lenRep - 1] << 8))) {
        Serial.printf("   Variateur %u : réponse abîmée (registre 0x%02X%02X)\n", req[0], req[2], req[3]);
        return false;
    }
    if (rep[1] & 0x80) {
        Serial.printf("   Variateur %u : refusé, code %u (registre 0x%02X%02X)\n", req[0], rep[2], req[2], req[3]);
        return false;
    }
    return true;
}

bool ecrire16(uint8_t adresse, uint16_t reg, uint16_t valeur)
{
    uint8_t req[8] = {adresse, 0x06, haut(reg), bas(reg), haut(valeur), bas(valeur), 0, 0};
    uint8_t rep[8];
    return transaction(req, sizeof(req), rep, sizeof(rep));
}

/* 32 bits : 2 registres, mot bas d'abord (C0A.06 = 0) */
bool ecrire32(uint8_t adresse, uint16_t reg, int32_t valeur)
{
    uint16_t motBas = (uint32_t)valeur & 0xFFFF;
    uint16_t motHaut = (uint32_t)valeur >> 16;
    uint8_t req[13] = {adresse, 0x10, haut(reg), bas(reg), 0x00, 0x02, 0x04,
                       haut(motBas), bas(motBas), haut(motHaut), bas(motHaut), 0, 0};
    uint8_t rep[8];
    return transaction(req, sizeof(req), rep, sizeof(rep));
}

bool lire16(uint8_t adresse, uint16_t reg, uint16_t &valeur)
{
    uint8_t req[8] = {adresse, 0x03, haut(reg), bas(reg), 0x00, 0x01, 0, 0};
    uint8_t rep[7];
    if (!transaction(req, sizeof(req), rep, sizeof(rep))) {
        return false;
    }
    valeur = (uint16_t)((rep[3] << 8) | rep[4]);
    return true;
}

bool lire32(uint8_t adresse, uint16_t reg, int32_t &valeur)
{
    uint8_t req[8] = {adresse, 0x03, haut(reg), bas(reg), 0x00, 0x02, 0, 0};
    uint8_t rep[9];
    if (!transaction(req, sizeof(req), rep, sizeof(rep))) {
        return false;
    }
    uint32_t motBas = (uint32_t)((rep[3] << 8) | rep[4]);
    uint32_t motHaut = (uint32_t)((rep[5] << 8) | rep[6]);
    valeur = (int32_t)((motHaut << 16) | motBas);
    return true;
}

/* ---------------------- Outils ---------------------- */

/* Registre du déplacement du segment k (0 à 15) : C11.06, puis C11.10 ... C11.F0 */
uint16_t registreSegment(size_t k)
{
    return (k == 0) ? 0x1106 : (uint16_t)(0x1100 + 0x10 * k);
}

/* Écart a - b le plus court "modulo un tour" (le codeur repasse par 0 après n - 1) */
int32_t ecartModulo(int32_t a, int32_t b, int32_t n)
{
    int32_t d = (a - b) % n;
    if (d > n / 2) {
        d -= n;
    } else if (d < -n / 2) {
        d += n;
    }
    return d;
}

const char *nomEtat(uint16_t etat)
{
    switch (etat) {
    case 0: return "pas prêt";
    case 1: return "hors couple";
    case 2: return "SOUS COUPLE";
    case 3: return "DÉFAUT";
    default: return "état ?";
    }
}

/* true dans correct si le variateur est réglé comme preparerRobot() le ferait */
bool reglageCorrect(uint8_t a, bool &correct)
{
    const uint16_t attendu[][2] = {{0x0000, 0}, {0x0300, 1}, {0x0414, 19}, {0x1100, 4},
                                   {0x1101, 1}, {0x1103, 1}, {0x1104, 16}, {0x1105, 1}};
    correct = true;
    for (const auto &p : attendu) {
        uint16_t v = 0;
        if (!lire16(a, p[0], v)) {
            return false;
        }
        correct = correct && v == p[1];
    }
    return true;
}

/* Réglage "At stop" (moteur HORS couple seulement) : mode position, planification interne,
   DI6 = départ, segments relatifs enchaînés, 16 segments à 0 */
bool regler(uint8_t a)
{
    uint16_t stockage = 1;
    uint16_t ordre = 1;
    uint16_t di5 = 0;
    if (!(lire16(a, 0x0A05, stockage) && lire16(a, 0x0A06, ordre) && lire16(a, 0x0410, di5))) {
        return false;
    }
    if (stockage != 0 || ordre != 0 || di5 != 1) {
        Serial.printf("   Réglez au panneau du variateur %u : C0A.05 = 0 (lu %u), C0A.06 = 0 (lu %u), "
                      "C04.10 = 1 (lu %u)\n", a, stockage, ordre, di5);
        return false;
    }
    if (!(ecrire16(a, 0x0000, 0) && ecrire16(a, 0x0300, 1) && ecrire16(a, 0x0414, 19)
          && ecrire16(a, 0x1100, 4) && ecrire16(a, 0x1101, 1) && ecrire16(a, 0x1103, 1)
          && ecrire16(a, 0x1104, 16) && ecrire16(a, 0x1105, 1))) {
        return false;
    }
    for (size_t k = 0; k < 16; k++) {
        if (!(ecrire32(a, registreSegment(k), 0) && ecrire16(a, registreSegment(k) + 2, 1)
              && ecrire32(a, registreSegment(k) + 4, RAMPE_MS) && ecrire32(a, registreSegment(k) + 6, RAMPE_MS))) {
            return false;
        }
    }
    return true;
}

/* ---------------------- Commandes ---------------------- */

void afficherTout()
{
    for (uint8_t a : ADRESSES) {
        int32_t position = 0;
        uint16_t etat = 0;
        if (lire32(a, 0x4016, position) && lire16(a, 0x410A, etat)) {
            Serial.printf("   M%u %6ld pas   %s%s\n", a, (long)position, nomEtat(etat), a == choisi ? "   <- choisi" : "");
        }
    }
}

void commandeOn()
{
    uint16_t etat = 0;
    if (!lire16(choisi, 0x410A, etat)) {
        return;
    }
    bool correct = false;
    if (!reglageCorrect(choisi, correct)) {
        return;
    }
    if (etat == 2) {
        if (correct) {
            Serial.printf("   M%u est déjà sous couple et réglé : il tient son bras.\n", choisi);
            lire32(choisi, 0x4016, positionOn);
        } else {
            Serial.printf("   M%u est sous couple mais mal réglé (autre programme). Le régler couperait "
                          "son couple :\n   tenez le bras, tapez off, puis on.\n", choisi);
        }
        return;
    }
    if (etat == 3) {
        Serial.printf("   M%u est en défaut : voir l'afficheur du variateur.\n", choisi);
        return;
    }
    /* Hors couple : on peut régler (C11.00 à C11.05), puis mettre sous couple */
    if (!ecrire16(choisi, 0x0415, 0)) {       // DI6 au repos avant tout
        return;
    }
    if (!correct && !regler(choisi)) {
        Serial.println("   Réglage impossible : moteur laissé hors couple.");
        return;
    }
    if (!ecrire16(choisi, 0x0411, 1)) {       // C04.11 = 1 : DI5 non câblée devient active (S-ON)
        return;
    }
    const uint32_t debut = millis();
    while (millis() - debut < 1000) {
        delay(50);
        if (lire16(choisi, 0x410A, etat) && etat == 2) {
            lire32(choisi, 0x4016, positionOn);
            Serial.printf("   M%u SOUS COUPLE : il tient son bras à %ld pas.\n", choisi, (long)positionOn);
            return;
        }
    }
    Serial.printf("   M%u n'est pas passé sous couple (état %u) : voir l'afficheur.\n", choisi, etat);
}

void commandeJog(int32_t n)
{
    if (n == 0 || abs(n) > MAX_PAS) {
        Serial.printf("   Entre 1 et %ld pas par commande.\n", (long)MAX_PAS);
        return;
    }
    uint16_t etat = 0;
    bool correct = false;
    int32_t pas = 0;
    int32_t depart = 0;
    if (!(lire16(choisi, 0x410A, etat) && reglageCorrect(choisi, correct) && lire32(choisi, 0x0002, pas)
          && lire32(choisi, 0x4016, depart))) {
        return;
    }
    if (etat != 2) {
        Serial.printf("   M%u n'est pas sous couple : tapez on d'abord.\n", choisi);
        return;
    }
    if (!correct || pas <= 0) {
        Serial.printf("   M%u mal réglé (C11.00 = 4 attendu) : tapez on.\n", choisi);
        return;
    }
    /* Segment 1 : le petit déplacement ; segments 2 à 16 remis à 0, car un autre programme
       (ligne droite) a pu les remplir et le variateur les enchaînerait */
    if (!(ecrire32(choisi, 0x1106, n) && ecrire16(choisi, 0x1108, VITESSE_RPM)
          && ecrire32(choisi, 0x110A, RAMPE_MS) && ecrire32(choisi, 0x110C, RAMPE_MS))) {
        return;
    }
    for (size_t k = 1; k < 16; k++) {
        if (!(ecrire32(choisi, registreSegment(k), 0) && ecrire16(choisi, registreSegment(k) + 2, 1))) {
            return;
        }
    }
    const int32_t cible = depart + n;
    const uint32_t limiteMs = (uint32_t)(abs(n) * 60000.0 / ((double)pas * VITESSE_RPM)) + 2 * RAMPE_MS + 2000;
    if (!ecrire16(choisi, 0x0415, 1)) {       // DI6 active : départ (et elle reste active)
        return;
    }
    int32_t position = depart;
    bool arrive = false;
    const uint32_t debut = millis();
    while (!arrive && millis() - debut < limiteMs) {
        arrive = lire32(choisi, 0x4016, position) && abs(ecartModulo(position, cible, pas)) <= TOLERANCE_PAS;
    }
    delay(300);                               // les derniers pas, DI6 toujours active
    ecrire16(choisi, 0x0415, 0);              // DI6 au repos : le moteur s'arrête et TIENT
    lire32(choisi, 0x4016, position);
    const int32_t total = ecartModulo(position, positionOn, pas);
    Serial.printf("   M%u : %ld -> %ld pas (%+ld pas = %+.2f°)%s ; depuis on : %+ld pas = %+.2f°\n",
                  choisi, (long)depart, (long)position, (long)ecartModulo(position, depart, pas),
                  ecartModulo(position, depart, pas) * 360.0 / pas, arrive ? "" : "  PAS ARRIVÉ (arrêté, sous couple)",
                  (long)total, total * 360.0 / pas);
}

void commandeOff()
{
    Serial.printf("   COUPURE du couple de M%u : son bras retombe.\n", choisi);
    ecrire16(choisi, 0x0415, 0);
    ecrire16(choisi, 0x0411, 0);              // C04.11 = 0 : DI5 (S-ON) inactive
}

void executer(char *ligne)
{
    /* minuscules, sans espaces au début */
    while (*ligne == ' ') {
        ligne++;
    }
    for (char *p = ligne; *p; p++) {
        *p = (char)tolower((unsigned char)*p);
    }
    if (*ligne == '\0') {
        afficherTout();
        return;
    }
    if (ligne[0] == 'm') {
        const long a = strtol(ligne + 1, nullptr, 10);
        choisi = 0;
        for (uint8_t x : ADRESSES) {
            if (x == a) {
                choisi = x;
            }
        }
        if (choisi == 0) {
            Serial.println("   Moteur inconnu (m 1, m 2 ou m 3).");
            return;
        }
        lire32(choisi, 0x4016, positionOn);
        Serial.printf("   Moteur %u choisi (son couple n'a pas changé).\n", choisi);
        afficherTout();
        return;
    }
    if (choisi == 0) {
        Serial.println("   Choisissez d'abord un moteur : m 1, m 2 ou m 3.");
        return;
    }
    if (strcmp(ligne, "on") == 0) {
        commandeOn();
    } else if (strcmp(ligne, "off") == 0) {
        commandeOff();
    } else if (ligne[0] == '+' || ligne[0] == '-') {
        char *fin = nullptr;
        long n = strtol(ligne + 1, &fin, 10);
        if (fin == ligne + 1) {
            n = PAS_DEFAUT;                   // "+" ou "-" seul
        }
        commandeJog(ligne[0] == '+' ? (int32_t)n : -(int32_t)n);
    } else {
        Serial.println("   Commandes : m 1 | on | + | - | +50 | -50 | off | Entrée (positions)");
    }
}

void setup()
{
    pinMode(PIN_DE_RE, OUTPUT);
    digitalWrite(PIN_DE_RE, LOW);             // réception : la ligne reste libre
    Serial.begin(115200);
    while (!Serial) {
    }
    delay(500);
    rs485.begin(DEBIT, SERIAL_8N1);
    /* Rien n'est écrit dans les variateurs au démarrage : leur couple ne change pas */
    Serial.println("\n=== Réglage pas à pas, un moteur à la fois (le couple n'est jamais coupé seul) ===");
    Serial.println("Commandes : m 1 | on | + | - | +50 | -50 | off | Entrée (positions)");
    afficherTout();
}

void loop()
{
    static char ligne[40];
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
