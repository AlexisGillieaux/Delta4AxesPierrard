/*
 * Dynamixel.cpp : protocole DYNAMIXEL 2.0, voir include/Dynamixel.h.
 * Paquet : FF FF FD 00, ID, longueur (2 octets), instruction, paramètres, CRC-16 de ROBOTIS.
 */
#include <Dynamixel.h>

namespace {
constexpr uint8_t ID_DIFFUSION = 0xFE;
constexpr uint8_t INST_PING = 0x01, INST_LECTURE = 0x02, INST_ECRITURE = 0x03, INST_STATUT = 0x55;
constexpr uint32_t ATTENTE_REPONSE_MS = 30;     // délai de réponse d'usine : 0,5 ms

/* CRC-16 de ROBOTIS (polynôme 0x8005, départ 0), sur tout le paquet sauf le CRC */
uint16_t crc(const uint8_t *octets, size_t n)
{
    uint16_t c = 0;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)octets[i] << 8;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x8005) : (uint16_t)(c << 1);
        }
    }
    return c;
}

const char *texteErreurStatut(uint8_t code)
{
    switch (code) {
    case 1: return "le moteur refuse : echec";
    case 2: return "le moteur refuse : instruction inconnue";
    case 3: return "le moteur refuse : CRC";
    case 4: return "le moteur refuse : valeur hors limites";
    case 5: return "le moteur refuse : longueur";
    case 6: return "le moteur refuse : valeur hors limites du registre";
    case 7: return "le moteur refuse : acces (EEPROM avec le couple actif ?)";
    default: return "le moteur refuse";
    }
}
}  // namespace

void Dynamixel::begin(uint32_t debit)
{
    serie_.begin(debit);
    serie_.transmitterEnable(oe_);              // OE à 1 pendant chaque envoi, 0 sinon
}

/* Les paramètres qui contiennent FF FF FD reçoivent un FD de plus (règle du protocole) */
void Dynamixel::envoyer(uint8_t id, uint8_t instruction, const uint8_t *params, size_t n)
{
    uint8_t paquet[48] = {0xFF, 0xFF, 0xFD, 0x00, id, 0, 0, instruction};
    size_t k = 8;
    for (size_t i = 0; i < n && k < sizeof(paquet) - 3; i++) {
        paquet[k++] = params[i];
        if (k >= 11 && paquet[k - 3] == 0xFF && paquet[k - 2] == 0xFF && paquet[k - 1] == 0xFD) {
            paquet[k++] = 0xFD;
        }
    }
    const uint16_t longueur = k - 5;            // instruction + paramètres + CRC
    paquet[5] = longueur & 0xFF;
    paquet[6] = longueur >> 8;
    const uint16_t c = crc(paquet, k);
    paquet[k++] = c & 0xFF;
    paquet[k++] = c >> 8;
    while (serie_.available() > 0) {            // restes d'un échange précédent
        serie_.read();
    }
    serie_.write(paquet, k);
    serie_.flush();                             // OE repasse à 0 : on écoute
}

/* Paquet de statut : nombre de paramètres, ou -1 (raison dans erreur_) */
int Dynamixel::recevoir(uint8_t &id, uint8_t &erreur, uint8_t *params, size_t max)
{
    uint8_t brut[48] = {0xFF, 0xFF, 0xFD, 0x00};
    size_t n = 0, attendu = 7;                  // en-tête (4) + ID + longueur (2)
    uint32_t fenetre = 0;                       // 4 derniers octets, pour trouver l'en-tête
    const uint32_t debut = millis();
    while (n < attendu) {
        if (millis() - debut > ATTENTE_REPONSE_MS) {
            erreur_ = (n == 0) ? "pas de reponse (alimentation 5 V, cable ?)" : "reponse incomplete";
            return -1;
        }
        if (serie_.available() <= 0) {
            continue;
        }
        const uint8_t octet = (uint8_t)serie_.read();
        if (n == 0) {                           // octets parasites ignorés jusqu'à FF FF FD 00
            fenetre = (fenetre << 8) | octet;
            n = (fenetre == 0xFFFFFD00) ? 4 : 0;
            continue;
        }
        brut[n++] = octet;
        if (n == 7) {
            attendu = 7 + (brut[5] | (brut[6] << 8));
            if (attendu > sizeof(brut) || attendu < 11) {
                erreur_ = "longueur de reponse impossible";
                return -1;
            }
        }
    }
    if (crc(brut, n - 2) != (brut[n - 2] | (brut[n - 1] << 8))) {
        erreur_ = "CRC faux (parasites sur DATA ?)";
        return -1;
    }
    if (brut[7] != INST_STATUT) {
        erreur_ = "ce n'est pas une reponse de moteur";
        return -1;
    }
    id = brut[4];
    erreur = brut[8];
    size_t p = 0;                               // paramètres, sans les FD ajoutés
    for (size_t i = 9; i < n - 2; i++) {
        if (i >= 12 && brut[i] == 0xFD && brut[i - 1] == 0xFD && brut[i - 2] == 0xFF && brut[i - 3] == 0xFF) {
            continue;
        }
        if (p < max) {
            params[p++] = brut[i];
        }
    }
    return (int)p;
}

int Dynamixel::echanger(uint8_t instruction, const uint8_t *params, size_t n, uint8_t *reponse, size_t max)
{
    envoyer(id, instruction, params, n);
    uint8_t idRecu, statut;
    const int recu = recevoir(idRecu, statut, reponse, max);
    if (recu < 0) {
        return -1;
    }
    alerte_ = (statut & 0x80) != 0;
    if (statut & 0x7F) {
        erreur_ = texteErreurStatut(statut & 0x7F);
        return -1;
    }
    return recu;
}

bool Dynamixel::ping(uint16_t &modele)
{
    envoyer(ID_DIFFUSION, INST_PING, nullptr, 0);
    uint8_t idRecu, statut, r[3];
    if (recevoir(idRecu, statut, r, sizeof(r)) != 3) {
        return false;
    }
    id = idRecu;
    alerte_ = (statut & 0x80) != 0;
    modele = r[0] | (r[1] << 8);
    return true;
}

bool Dynamixel::lire(uint16_t registre, uint8_t taille, uint32_t &valeur)
{
    const uint8_t params[4] = {(uint8_t)registre, (uint8_t)(registre >> 8), taille, 0};
    uint8_t r[4] = {};
    if (taille > 4 || echanger(INST_LECTURE, params, 4, r, sizeof(r)) != taille) {
        if (taille > 4) {
            erreur_ = "lecture de plus de 4 octets";
        }
        return false;
    }
    valeur = r[0] | (r[1] << 8) | ((uint32_t)r[2] << 16) | ((uint32_t)r[3] << 24);
    return true;
}

bool Dynamixel::ecrire(uint16_t registre, uint8_t taille, uint32_t valeur)
{
    uint8_t params[6] = {(uint8_t)registre, (uint8_t)(registre >> 8)};
    if (taille > 4) {
        erreur_ = "ecriture de plus de 4 octets";
        return false;
    }
    for (uint8_t i = 0; i < taille; i++) {
        params[2 + i] = (uint8_t)(valeur >> (8 * i));
    }
    uint8_t r[4];
    return echanger(INST_ECRITURE, params, 2 + taille, r, sizeof(r)) >= 0;
}
