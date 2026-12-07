/*
 * test_positions.cpp
 *
 * LECTURE SEULE des positions des variateurs, pour régler AU PANNEAU le sens de rotation
 * (C00.01) et le zéro (C10.0B, C10.00) de chaque bras en le tournant à la main.
 * Ce programme ne peut PAS faire bouger un moteur ni changer son couple : il n'envoie que
 * des lectures Modbus (fonction 0x03) et ne contient aucune fonction d'écriture.
 *
 * Pourquoi au panneau et pas par le programme : avec C0A.05 = 0, ce que le Teensy écrit
 * n'est pas enregistré, et C00.01 ne s'applique qu'après extinction du variateur : un sens
 * écrit par Modbus disparaîtrait justement à ce moment-là.
 *
 * Affichage, une ligne par moteur toutes les PERIODE_MS :
 *   M1   5139 pas  augmente      C00.01 = 0   C10.1E = 0   hors couple
 *   - augmente / diminue / fixe : sens de variation depuis la ligne précédente ;
 *   - SAUT 9999 <-> 0 : la position a fait le tour du codeur (à éviter sur la course du bras) ;
 *   - C00.01 et C10.1E relus à chaque fois : les changements faits au panneau s'affichent
 *     tout de suite (C00.01 ne prend effet qu'après extinction et rallumage du variateur) ;
 *   - avec ZERO_REGLE = true, l'angle en plus : SENS x (position - ZERO_PAS) x 360 / C00.02
 *     (convention de DeltaCoord : θ = 0 bras horizontal, θ > 0 vers le bas).
 *
 * Réglage d'un bras (moteur hors couple : variateur éteint puis rallumé, ou C04.11 = 0) :
 *   1. Sens : abaisser le bras ; la position doit AUGMENTER (sinon C00.01 = l'autre valeur,
 *      éteindre et rallumer le variateur, vérifier). À faire AVANT le zéro.
 *   2. Zéro : bras calé à l'horizontale, C10.0A = 0, C10.0B = 5000, C10.00 = 3 : la
 *      position doit passer à 5000 ; puis C10.00 = 0. Éteindre et rallumer le variateur :
 *      bras toujours calé, elle doit rester à environ 5000.
 *   3. Sur toute la course du bras : jamais de "SAUT 9999 <-> 0".
 *
 * Câblage : le même que test_rs485 (broche 8 -> DI, broche 7 <- RO, broche 2 -> DE et RE).
 * Lancement : PlatformIO > PROJECT TASKS > test_positions > Upload and Monitor.
 */

#include <Arduino.h>

/* ============================ RÉGLAGES ============================ */

const uint8_t ADRESSES[] = {1, 2, 3};         // variateurs à lire (C0A.00)
constexpr uint32_t DEBIT = 115200;            // C0A.01 = 7
constexpr uint32_t ATTENTE_REPONSE_MS = 100;  // temps laissé au variateur pour répondre
constexpr uint32_t PERIODE_MS = 500;          // un affichage toutes les 500 ms
constexpr int32_t SEUIL_PAS = 3;              // en dessous : "fixe" (bruit de mesure)
constexpr bool ZERO_REGLE = false;            // true une fois le zéro réglé : affiche aussi les angles
constexpr int32_t ZERO_PAS = 5000;            // position à θ = 0 (bras horizontal)
constexpr int8_t SENS = 1;                    // +1 : θ augmente avec la position
constexpr uint8_t PIN_DE_RE = 2;              // DE et RE du MAX3485, reliées ensemble

HardwareSerialIMXRT &rs485 = Serial2;         // RX2 = broche 7, TX2 = broche 8

/* ================================================================== */

constexpr size_t NB_MOTEURS = sizeof(ADRESSES);
int32_t pasParTour[NB_MOTEURS];               // C00.02 de chaque variateur (0 : inconnu)
int32_t precedente[NB_MOTEURS];               // position lue à l'affichage précédent
bool connue[NB_MOTEURS];                      // precedente est valable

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

/* SEULE requête du programme : lecture (fonction 0x03) de nbMots registres à partir de
   reg. Retourne false sans réponse valide (absente, abîmée ou refus). */
bool lire(uint8_t adresse, uint16_t reg, uint8_t nbMots, uint16_t mots[])
{
    uint8_t req[8] = {adresse, 0x03, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), 0x00, nbMots, 0, 0};
    const uint16_t crc = crc16(req, 6);
    req[6] = (uint8_t)(crc & 0xFF);
    req[7] = (uint8_t)(crc >> 8);

    delay(2);                                 // silence entre deux trames (> 1,75 ms)
    rs485.clear();
    digitalWrite(PIN_DE_RE, HIGH);
    rs485.write(req, sizeof(req));
    rs485.flush();
    digitalWrite(PIN_DE_RE, LOW);

    const size_t attendus = 5 + 2 * nbMots;   // adresse, 0x03, nb d'octets, données, CRC
    uint8_t rep[16];
    size_t n = 0;
    const uint32_t debut = millis();
    while (n < attendus && millis() - debut < ATTENTE_REPONSE_MS) {
        if (rs485.available() > 0) {
            rep[n++] = (uint8_t)rs485.read();
        }
    }
    if (n < attendus || rep[0] != adresse || rep[1] != 0x03 || rep[2] != 2 * nbMots
        || crc16(rep, attendus - 2) != (uint16_t)(rep[attendus - 2] | (rep[attendus - 1] << 8))) {
        return false;
    }
    for (uint8_t k = 0; k < nbMots; k++) {
        mots[k] = (uint16_t)((rep[3 + 2 * k] << 8) | rep[4 + 2 * k]);
    }
    return true;
}

bool lire16(uint8_t adresse, uint16_t reg, uint16_t &valeur)
{
    return lire(adresse, reg, 1, &valeur);
}

/* 32 bits : mot bas d'abord (C0A.06 = 0) */
bool lire32(uint8_t adresse, uint16_t reg, int32_t &valeur)
{
    uint16_t mots[2];
    if (!lire(adresse, reg, 2, mots)) {
        return false;
    }
    valeur = (int32_t)(((uint32_t)mots[1] << 16) | mots[0]);
    return true;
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

/* Sens de variation depuis la lecture précédente */
const char *variation(size_t i, int32_t position)
{
    if (!connue[i]) {
        return "";
    }
    const int32_t d = position - precedente[i];
    if (pasParTour[i] > 0 && abs(d) > pasParTour[i] / 2) {
        return "SAUT 9999 <-> 0";
    }
    if (d > SEUIL_PAS) {
        return "augmente";
    }
    if (d < -SEUIL_PAS) {
        return "diminue";
    }
    return "fixe";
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
    Serial.println("\n=== LECTURE SEULE des positions (aucune écriture dans les variateurs) ===");
    Serial.println("Sens : abaisser le bras -> la position doit AUGMENTER. Zéro : bras horizontal = 5000.");

    for (size_t i = 0; i < NB_MOTEURS; i++) {
        uint16_t absolu = 0;
        pasParTour[i] = 0;
        connue[i] = false;
        if (!(lire32(ADRESSES[i], 0x0002, pasParTour[i]) && lire16(ADRESSES[i], 0x0007, absolu))) {
            Serial.printf("M%u : pas de réponse (adresse C0A.00, câble, résistances de polarisation ?)\n",
                          ADRESSES[i]);
            continue;
        }
        Serial.printf("M%u : C00.02 = %ld pas/tour, C00.07 = %u%s\n", ADRESSES[i], (long)pasParTour[i],
                      absolu, absolu == 3 ? " (absolu sur un tour)" : " (ATTENTION : 3 attendu)");
    }
    if (!ZERO_REGLE) {
        Serial.println("Zéro pas encore réglé : positions brutes seulement (ZERO_REGLE = false)");
    }
    Serial.println();
}

void loop()
{
    for (size_t i = 0; i < NB_MOTEURS; i++) {
        int32_t position = 0;
        int32_t decalage = 0;
        uint16_t etat = 0;
        uint16_t sens = 0;
        if (!(lire32(ADRESSES[i], 0x4016, position) && lire16(ADRESSES[i], 0x410A, etat)
              && lire16(ADRESSES[i], 0x0001, sens) && lire32(ADRESSES[i], 0x101E, decalage))) {
            Serial.printf("M%u   pas de réponse\n", ADRESSES[i]);
            connue[i] = false;
            continue;
        }
        Serial.printf("M%u %6ld pas  %-16s", ADRESSES[i], (long)position, variation(i, position));
        if (ZERO_REGLE && pasParTour[i] > 0) {
            Serial.printf("%+7.2f°  ", SENS * (position - ZERO_PAS) * 360.0 / pasParTour[i]);
        }
        Serial.printf("C00.01 = %u   C10.1E = %ld   %s\n", sens, (long)decalage, nomEtat(etat));
        precedente[i] = position;
        connue[i] = true;
    }
    Serial.println();
    delay(PERIODE_MS);
}
