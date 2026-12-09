/*
 * test_rs485_bitbang.cpp
 *
 * Même test que test_rs485_simple.cpp (lecture des températures U40.30 et U40.31 de
 * chaque variateur, une fois par seconde), mais SANS Serial2 : le Teensy fabrique et
 * lit lui-même chaque bit de la liaison série ("bit banging").
 *   - Émission  : la broche 8 (-> DI) est mise à 0 ou à 1, bit par bit, au bon moment.
 *   - Réception : la broche 7 (<- RO) est lue au milieu de chaque bit.
 *   - Les temps sont comptés en cycles du processeur (compteur ARM_DWT_CYCCNT, 600 MHz) :
 *     1 bit à 115200 bauds = 8,68 µs = 5208 cycles.
 *   - Les interruptions sont coupées pendant l'échange (au plus ~100 ms) : sinon une
 *     interruption (USB, horloge) pourrait retarder une lecture de plusieurs µs, presque
 *     un demi-bit.
 *
 * Rappel : une liaison série au repos est à 1. Chaque octet fait 10 bits de 8,68 µs :
 *   bit de start (0), 8 bits de données (poids faible d'abord), bit de stop (1).
 *   Exemple, 0x01 :  repos 1 | start 0 | 1 0 0 0 0 0 0 0 | stop 1 | repos 1 ...
 *
 *   Trame envoyée au variateur 1 : 01 03 40 30 00 02 D1 C4   (voir test_rs485_simple.cpp)
 *   Réponse attendue (9 octets)  : 01 03 04 [IGBT : 2 octets] [moteur : 2 octets] CRC CRC
 *
 * En plus de test_rs485_simple, ce programme affiche :
 *   - le niveau de la broche 7 juste après la question, avant la réponse. Il doit être à 1 ;
 *     à 0, le bit de start de la réponse est invisible (bus non polarisé : voir les 470 ohms) ;
 *   - le délai entre la fin de la question et le début de la réponse (réglé par C0A.03) ;
 *   - le nombre de bits de stop faux (lus à 0 au lieu de 1).
 *
 * Câblage : le même que test_rs485 (PCB ou module sur breadboard) :
 *   broche 8 -> DI, broche 7 <- RO, broche 2 -> DE et RE (reliées ensemble).
 *
 * Lancement : PlatformIO > PROJECT TASKS > test_rs485_bitbang > Upload and Monitor.
 */

#include <Arduino.h>

/* ============================ RÉGLAGES ============================ */

const uint8_t ADRESSES[] = {1, 2};            // adresses des variateurs à interroger (C0A.00)
constexpr uint32_t DEBIT = 115200;            // doit valoir C0A.01 des variateurs (7 = 115200)
constexpr uint32_t ATTENTE_REPONSE_MS = 100;  // temps laissé au variateur pour commencer à répondre
constexpr uint32_t SILENCE_FIN_US = 2000;     // fin de la réponse : aucun octet pendant ce temps
constexpr uint32_t PERIODE_MS = 1000;         // pause entre deux tours de lecture
constexpr uint8_t PIN_DE_RE = 2;              // DE et RE du MAX485 / MAX3485, reliées ensemble
constexpr uint8_t PIN_TX = 8;                 // -> DI : bits envoyés au variateur
constexpr uint8_t PIN_RX = 7;                 // <- RO : bits reçus du variateur

/* ================================================================== */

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

/* ------------------------- Temps ------------------------- */

/* Nombre de cycles du processeur pour n demi-bits (1 demi-bit = 4,34 µs à 115200 bauds).
   On compte en demi-bits pour pouvoir viser le milieu d'un bit (1,5 bit, 2,5 bits...). */
uint32_t demiBits(uint32_t n)
{
    return (uint32_t)((uint64_t)n * F_CPU_ACTUAL / (2 * DEBIT));
}

/* Attend que "cycles" cycles se soient écoulés depuis l'instant "debut" */
void attendreDepuis(uint32_t debut, uint32_t cycles)
{
    while (ARM_DWT_CYCCNT - debut < cycles) {
    }
}

/* true si plus de "cycles" cycles se sont écoulés depuis l'instant "debut" */
bool depasse(uint32_t debut, uint32_t cycles)
{
    return ARM_DWT_CYCCNT - debut > cycles;
}

/* ------------------------- Émission ------------------------- */

/* Envoie les octets sur la broche 8, bit par bit. La carte doit déjà avoir pris la ligne
   (DE = 1). Chaque changement est placé à un instant compté depuis le début : les petits
   retards ne s'additionnent pas d'un bit à l'autre. */
void envoyerOctets(const uint8_t *octets, size_t n)
{
    uint32_t debut = ARM_DWT_CYCCNT;
    uint32_t numeroBit = 1;                   // bit 0 : 1 bit de repos (1) avant le premier start
    digitalWriteFast(PIN_TX, HIGH);
    for (size_t i = 0; i < n; i++) {
        uint16_t bits = (uint16_t)(0x200 | (octets[i] << 1));   // start 0, 8 données, stop 1
        for (int k = 0; k < 10; k++) {
            attendreDepuis(debut, demiBits(2 * numeroBit));
            digitalWriteFast(PIN_TX, (bits >> k) & 1);
            numeroBit++;
        }
    }
    attendreDepuis(debut, demiBits(2 * numeroBit));   // fin du dernier bit de stop
}

/* ------------------------- Réception ------------------------- */

/* Reçoit les octets sur la broche 7 comme le ferait un UART : il faut voir la ligne à 1
   (repos ou bit de stop), puis le front descendant 1 -> 0 marque le début du bit de start ;
   chaque bit est lu en son milieu. "finQuestion" : instant où la ligne a été libérée.
   Retourne le nombre d'octets reçus. */
size_t recevoirOctets(uint8_t *recu, size_t max, uint32_t finQuestion,
                      uint32_t &cyclesAvantReponse, uint32_t &stopsFaux)
{
    const uint32_t limitePremier = ATTENTE_REPONSE_MS * (F_CPU_ACTUAL / 1000);
    const uint32_t limiteSuivant = SILENCE_FIN_US * (F_CPU_ACTUAL / 1000000);
    uint32_t reference = finQuestion;
    uint32_t limite = limitePremier;
    size_t n = 0;
    cyclesAvantReponse = 0;
    stopsFaux = 0;

    while (n < max) {
        /* 1. Ligne à 1, puis front descendant = début du bit de start */
        while (digitalReadFast(PIN_RX) == LOW) {
            if (depasse(reference, limite)) {
                return n;
            }
        }
        while (digitalReadFast(PIN_RX) == HIGH) {
            if (depasse(reference, limite)) {
                return n;
            }
        }
        uint32_t debut = ARM_DWT_CYCCNT;

        /* 2. Milieu du bit de start : la ligne doit encore être à 0, sinon c'était un parasite */
        attendreDepuis(debut, demiBits(1));
        if (digitalReadFast(PIN_RX) == HIGH) {
            continue;
        }
        if (n == 0) {
            cyclesAvantReponse = debut - finQuestion;
        }

        /* 3. Les 8 bits de données, au milieu de chaque bit, poids faible d'abord */
        uint8_t octet = 0;
        for (int i = 0; i < 8; i++) {
            attendreDepuis(debut, demiBits(3 + 2 * i));
            if (digitalReadFast(PIN_RX) == HIGH) {
                octet |= (uint8_t)(1 << i);
            }
        }

        /* 4. Bit de stop, au milieu du 10e bit : il doit être à 1 */
        attendreDepuis(debut, demiBits(19));
        if (digitalReadFast(PIN_RX) == LOW) {
            stopsFaux++;
        }
        recu[n++] = octet;

        /* L'octet suivant doit commencer dans les SILENCE_FIN_US, sinon la réponse est finie */
        reference = ARM_DWT_CYCCNT;
        limite = limiteSuivant;
    }
    return n;
}

/* ------------------------- Échange ------------------------- */

void lireTemperature(uint8_t adresse)
{
    Serial.printf("--- Variateur %u ---\n", (unsigned)adresse);

    /* Trame de lecture, avec l'adresse de ce variateur */
    uint8_t trame[8] = {adresse, 0x03, 0x40, 0x30, 0x00, 0x02, 0, 0};
    uint16_t crc = crc16(trame, 6);
    trame[6] = (uint8_t)(crc & 0xFF);         // CRC : octet de poids faible en premier
    trame[7] = (uint8_t)(crc >> 8);

    uint8_t recu[64];
    uint32_t cyclesAvantReponse = 0;
    uint32_t stopsFaux = 0;

    noInterrupts();                           // timing exact : rien ne doit interrompre l'échange
    digitalWriteFast(PIN_DE_RE, HIGH);        // le Teensy prend la ligne
    envoyerOctets(trame, sizeof(trame));
    digitalWriteFast(PIN_DE_RE, LOW);         // libère la ligne pour la réponse du variateur
    uint32_t finQuestion = ARM_DWT_CYCCNT;
    attendreDepuis(finQuestion, demiBits(4)); // 2 bits (17 µs) : RO a pris le niveau de la ligne
    uint8_t niveauRepos = digitalReadFast(PIN_RX);
    size_t n = recevoirOctets(recu, sizeof(recu), finQuestion, cyclesAvantReponse, stopsFaux);
    interrupts();

    /* Affichage, une fois les interruptions rétablies */
    Serial.print("Envoyé :");
    for (uint8_t octet : trame) {
        Serial.printf(" %02X", octet);
    }
    Serial.println();
    Serial.printf("Broche 7 juste après la question : %u %s\n", (unsigned)niveauRepos,
                  niveauRepos ? "(repos à 1 : normal)"
                              : "(repos à 0 : le bit de start de la réponse sera invisible)");
    Serial.printf("Reçu   : %u octet(s)", (unsigned)n);
    for (size_t i = 0; i < n && i < 32; i++) {
        Serial.printf(" %02X", recu[i]);
    }
    Serial.println(n > 32 ? " ..." : "");
    if (n > 0) {
        Serial.printf("  Début de la réponse : %lu µs après la question ; bits de stop faux : %lu\n",
                      (unsigned long)(cyclesAvantReponse / (F_CPU_ACTUAL / 1000000)),
                      (unsigned long)stopsFaux);
    }

    /* Recherche de la réponse attendue ([adresse] 03 04 + 4 octets + CRC valide),
       éventuellement précédée de parasites */
    for (size_t i = 0; i + 9 <= n; i++) {
        const uint8_t *r = recu + i;
        uint16_t crcRecu = (uint16_t)(r[7] | (r[8] << 8));
        if (r[0] == adresse && r[1] == 0x03 && r[2] == 0x04 && crc16(r, 7) == crcRecu) {
            int16_t igbt = (int16_t)((r[3] << 8) | r[4]);
            int16_t moteur = (int16_t)((r[5] << 8) | r[6]);
            if (i > 0) {
                Serial.printf("(réponse trouvée après %u octet(s) parasite(s))\n", (unsigned)i);
            }
            Serial.printf("  Module de puissance (U40.30) : %.1f °C\n", igbt / 10.0);
            Serial.printf("  Moteur (U40.31)              : %.1f °C\n", moteur / 10.0);
            return;
        }
    }

    Serial.println("Pas de réponse valide.");
    if (n == 0) {
        Serial.printf("  Rien n'est revenu : au panneau de ce variateur, vérifiez C0A.00 = %u,\n"
                      "  C0A.01 = 7 (115200) et C0A.02 = 0, puis éteint/rallumé. Si c'est le\n"
                      "  variateur 2 : vérifiez le câble entre CN4 du variateur 1 et CN3 du variateur 2.\n",
                      (unsigned)adresse);
    } else {
        Serial.println("  Octets reçus mais pas de trame valide : repos de la ligne à 0 (voir plus haut),\n"
                       "  A et B inversés, masse non reliée, ou débit différent (C0A.01).");
    }
}

void setup()
{
    /* En premier : la carte écoute (DE = 0) et la ligne série d'émission est au repos (1) */
    pinMode(PIN_DE_RE, OUTPUT);
    digitalWriteFast(PIN_DE_RE, LOW);
    pinMode(PIN_TX, OUTPUT);
    digitalWriteFast(PIN_TX, HIGH);
    pinMode(PIN_RX, INPUT_PULLUP);            // 22 kOhm vers 3,3 V : à 1 quand RO est déconnecté

    Serial.begin(115200);                     // USB vers le PC
    while (!Serial) {                         // attend l'ouverture du moniteur série
    }
    delay(500);
    Serial.printf("\n=== Bit banging : lecture des températures (%lu bauds, 1 bit = %lu cycles"
                  " à %lu MHz, DE/RE broche %u) ===\n",
                  (unsigned long)DEBIT, (unsigned long)demiBits(2),
                  (unsigned long)(F_CPU_ACTUAL / 1000000), (unsigned)PIN_DE_RE);
}

void loop()
{
    for (uint8_t adresse : ADRESSES) {
        lireTemperature(adresse);
    }
    Serial.println();
    delay(PERIODE_MS);
}
