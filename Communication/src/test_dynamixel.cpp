/*
 * test_dynamixel.cpp : premiers essais des 2 servos DYNAMIXEL XC330-M181-T, sans logiciel de
 * ROBOTIS : la pince, et la rotation du plateau (4e axe, "préhenseur" sur le PCB).
 *
 * Câblage (KiCad) : chaque moteur a son propre bus TTL 3,3 V, avec un SN74LVC2G241 qui fait le
 * demi-duplex. OE à 1 : le Teensy parle sur DATA ; OE à 0 (pull-down 10k au démarrage) : il
 * écoute. Le Teensy met OE à 1 tout seul pendant chaque envoi (transmitterEnable).
 *   Pince    (DRIVER_PINCE_2)      : Serial7, RX7 broche 28, TX7 broche 29, OE broche 30
 *   Rotation (MOTEUR_PREHENSEUR_3) : Serial8, RX8 broche 34, TX8 broche 35, OE broche 36
 * Un bus par moteur : les deux gardent leurs réglages d'usine (ID 1, 57600 bauds), sans adressage.
 *
 * Protocole DYNAMIXEL 2.0 : FF FF FD 00, ID, longueur (2 octets), instruction, paramètres, CRC-16.
 * Registres de la série X (e-manual ROBOTIS) : voir la liste REG_... plus bas.
 *
 * Commandes (moniteur série, minuscules) :
 *   pince | rot      choisir le moteur (au démarrage : la pince)
 *   ping             cherche le moteur (diffusion, ID inconnu accepté) : ID, modèle, firmware
 *   scan             essaie toutes les vitesses du bus si ping ne trouve rien
 *   info             modèle, ID, vitesse, mode, couple, position, tension, température, erreurs
 *   led 1 | led 0    allume / éteint la LED du moteur : PREMIER ESSAI, rien ne bouge
 *   on | off         couple. on : le moteur tient sa position actuelle, sans bouger
 *   a 90             va à 90° (0 à 360°, 180 = milieu), lentement, puis affiche l'arrivée.
 *                    Rotation : 0 à 320,9° seulement (zéro du plateau à 150,9° = 1717 pas,
 *                    jamais plus de 170° de part et d'autre : câble de la pince)
 *   + | -            10° de plus ou de moins
 *   vit 20           vitesse des mouvements, 1 à 100 (x 0,229 tr/min ; 20 = 27°/s)
 *   force 50         serrage : mode 5 (position avec courant limité) et force à 50 % du courant
 *                    maximum du moteur. "a" vers une position au-delà de la pièce : le moteur
 *                    s'arrête sur la pièce et la SERRE avec cette force, sans surcharge. Changer
 *                    de mode demande le couple coupé (off) ; en mode 5, force se change en serrant.
 *   position         retour au mode position normal (3), couple coupé
 *   reboot           redémarre le moteur (efface une erreur, ex. surcharge) ; couple coupé
 *   ? ou Entrée      cette aide
 *
 * Sécurité : aucun mouvement sans "on" puis "a" ou +/-. Le moteur ne va jamais plus vite que
 * "vit". off le libère. Pince montée : commencer par de petits angles (le moteur force sur une
 * butée jusqu'à son arrêt en surcharge, voyant qui clignote : reboot).
 */

#include <Arduino.h>

/* ============================ RÉGLAGES ============================ */

constexpr uint32_t DEBIT_USINE = 57600;         // vitesse d'usine des XC330
constexpr uint8_t ID_DIFFUSION = 0xFE;          // ping à tous les ID
constexpr uint32_t ATTENTE_REPONSE_MS = 30;     // réponse d'un moteur (délai d'usine : 0,5 ms)
constexpr uint32_t VITESSE_DEFAUT = 20;         // Profile Velocity : 20 x 0,229 tr/min = 27°/s
constexpr uint32_t ACCELERATION = 10;           // Profile Acceleration (x 214,6 tr/min²)
constexpr double PAS_PAR_TOUR = 4096.0;
constexpr double PAS_PLUS_MOINS_DEG = 10.0;
constexpr uint32_t DUREE_MOUVEMENT_MAX_MS = 15000;
constexpr uint32_t ARRET_MS = 400;              // plus de 2 pas en 400 ms : le moteur est bloqué (pièce)

/* Rotation du plateau : θ4 = 0 à 1717 pas (150,9°), butées à 170° de part et d'autre (comme
   main.cpp). En mode 3 (un tour, 0 à 360°), ce test ne va qu'entre 0 et 320,9° (θ4 de -150,9 à
   +170) et ne part que de là : plus bas que 0°, il faut le mode 4 de main.cpp. */
constexpr int32_t ROT_ZERO_PAS = 1717;
constexpr int32_t ROT_MAX_PAS = ROT_ZERO_PAS + (int32_t)(170.0 * PAS_PAR_TOUR / 360.0);   // 3651 pas = 320,9°

/* Registres de la série X (adresse, taille en octets) */
constexpr uint16_t REG_MODELE = 0;              // 2
constexpr uint16_t REG_FIRMWARE = 6;            // 1
constexpr uint16_t REG_ID = 7;                  // 1
constexpr uint16_t REG_DEBIT = 8;               // 1 : 0 = 9600, 1 = 57600, 2 = 115200, 3 = 1M...
constexpr uint16_t REG_PILOTAGE = 10;           // 1 : Drive Mode, bit 2 = profil en temps (main.cpp le met
                                                // sur la rotation : "vit" y serait une durée en ms)
constexpr uint16_t REG_MODE = 11;              // 1 : 3 = position (usine), 5 = position + courant limité
constexpr uint16_t REG_LIMITE_COURANT = 38;     // 2 : courant maximum du moteur (EEPROM)
constexpr uint16_t REG_COUPLE = 64;             // 1
constexpr uint16_t REG_LED = 65;                // 1
constexpr uint16_t REG_ERREUR_MATERIEL = 70;    // 1
constexpr uint16_t REG_COURANT_MAX = 102;       // 2 : Goal Current, la force en mode 5
constexpr uint16_t REG_ACCELERATION = 108;      // 4
constexpr uint16_t REG_VITESSE = 112;           // 4
constexpr uint16_t REG_CONSIGNE = 116;          // 4 : Goal Position
constexpr uint16_t REG_EN_MOUVEMENT = 122;      // 1
constexpr uint16_t REG_COURANT = 126;           // 2 : Present Current (signé)
constexpr uint16_t REG_POSITION = 132;          // 4 : Present Position
constexpr uint16_t REG_TENSION = 144;           // 2 : 0,1 V
constexpr uint16_t REG_TEMPERATURE = 146;       // 1 : °C

constexpr uint8_t INST_PING = 0x01, INST_LECTURE = 0x02, INST_ECRITURE = 0x03, INST_REBOOT = 0x08;
constexpr uint8_t INST_STATUT = 0x55;

/* ================================================================== */

struct Moteur {
    const char *nom;
    HardwareSerialIMXRT &serie;
    uint8_t oe;
    uint32_t debit;
    uint8_t id;
};
Moteur pince = {"pince", Serial7, 30, DEBIT_USINE, 1};
Moteur rotation = {"rotation", Serial8, 36, DEBIT_USINE, 1};
Moteur *moteur = &pince;
uint32_t vitesse = VITESSE_DEFAUT;
bool alerteDite = false;                        // une seule ligne d'alerte par commande

/* ------------------------- Protocole 2.0 ------------------------- */

/* CRC-16 de ROBOTIS (polynôme 0x8005, départ 0), sur tout le paquet sauf le CRC */
uint16_t crcDynamixel(const uint8_t *octets, size_t n)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)octets[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* Envoie un paquet. Les paramètres qui contiennent FF FF FD reçoivent un FD de plus (règle du
   protocole, pour ne pas ressembler à un début de paquet). */
void envoyer(Moteur &m, uint8_t id, uint8_t instruction, const uint8_t *params, size_t n)
{
    uint8_t paquet[64] = {0xFF, 0xFF, 0xFD, 0x00, id, 0, 0, instruction};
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
    const uint16_t crc = crcDynamixel(paquet, k);
    paquet[k++] = crc & 0xFF;
    paquet[k++] = crc >> 8;
    while (m.serie.available() > 0) {           // restes d'un échange précédent
        m.serie.read();
    }
    m.serie.write(paquet, k);
    m.serie.flush();                            // OE repasse à 0 : le Teensy écoute
}

/* Reçoit un paquet de statut. Retourne le nombre de paramètres (ou -1, raison dans *raison). */
int recevoir(Moteur &m, uint8_t &id, uint8_t &erreur, uint8_t *params, size_t max, const char **raison)
{
    uint8_t brut[64] = {0xFF, 0xFF, 0xFD, 0x00};
    size_t n = 0, attendu = 7;                  // en-tête (4) + ID + longueur (2)
    uint32_t fenetre = 0;                       // 4 derniers octets, pour trouver l'en-tête
    bool recu = false;
    const uint32_t debut = millis();
    while (n < attendu) {
        if (millis() - debut > ATTENTE_REPONSE_MS) {
            *raison = !recu ? "aucune reponse" : (n == 0 ? "octets recus, mais pas de paquet" : "reponse incomplete");
            return -1;
        }
        if (m.serie.available() <= 0) {
            continue;
        }
        const uint8_t octet = (uint8_t)m.serie.read();
        recu = true;
        if (n == 0) {                           // octets parasites ignorés jusqu'à FF FF FD 00
            fenetre = (fenetre << 8) | octet;
            n = (fenetre == 0xFFFFFD00) ? 4 : 0;
            continue;
        }
        brut[n++] = octet;
        if (n == 7) {
            attendu = 7 + (brut[5] | (brut[6] << 8));
            if (attendu > sizeof(brut) || attendu < 11) {
                *raison = "longueur de reponse impossible";
                return -1;
            }
        }
    }
    if (crcDynamixel(brut, n - 2) != (brut[n - 2] | (brut[n - 1] << 8))) {
        *raison = "CRC faux (parasites sur DATA ?)";
        return -1;
    }
    if (brut[7] != INST_STATUT) {
        *raison = "ce n'est pas une reponse de moteur";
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

const char *texteErreur(uint8_t erreur)
{
    static const char *TEXTES[] = {"", "echec", "instruction inconnue", "CRC refuse", "valeur hors limites",
                                   "longueur fausse", "valeur hors limites du registre", "acces refuse "
                                   "(registre en lecture seule, ou EEPROM avec le couple actif)"};
    const uint8_t code = erreur & 0x7F;
    return code < sizeof(TEXTES) / sizeof(TEXTES[0]) ? TEXTES[code] : "erreur inconnue";
}

/* Un échange avec le moteur choisi. false (et la raison sur le PC) si ça n'a pas marché. */
int echanger(Moteur &m, uint8_t instruction, const uint8_t *params, size_t n, uint8_t *reponse, size_t max)
{
    envoyer(m, m.id, instruction, params, n);
    uint8_t id, erreur;
    const char *raison = "";
    const int recu = recevoir(m, id, erreur, reponse, max, &raison);
    if (recu < 0) {
        Serial.printf("   %s (ID %u, %lu bauds) : %s\n", m.nom, m.id, (unsigned long)m.debit, raison);
        return -1;
    }
    if ((erreur & 0x80) && !alerteDite) {
        alerteDite = true;
        Serial.printf("   ALERTE du moteur : erreur materielle (voir info, puis reboot)\n");
    }
    if (erreur & 0x7F) {
        Serial.printf("   Le moteur refuse : %s\n", texteErreur(erreur));
        return -1;
    }
    return recu;
}

bool lire(Moteur &m, uint16_t registre, uint8_t taille, uint32_t &valeur)
{
    const uint8_t params[4] = {(uint8_t)registre, (uint8_t)(registre >> 8), taille, 0};
    uint8_t r[4] = {};
    if (echanger(m, INST_LECTURE, params, 4, r, sizeof(r)) != taille) {
        return false;
    }
    valeur = r[0] | (r[1] << 8) | ((uint32_t)r[2] << 16) | ((uint32_t)r[3] << 24);
    return true;
}

bool ecrire(Moteur &m, uint16_t registre, uint8_t taille, uint32_t valeur)
{
    uint8_t params[6] = {(uint8_t)registre, (uint8_t)(registre >> 8)};
    for (uint8_t i = 0; i < taille; i++) {
        params[2 + i] = (uint8_t)(valeur >> (8 * i));
    }
    uint8_t r[4];
    return echanger(m, INST_ECRITURE, params, 2 + taille, r, sizeof(r)) >= 0;
}

/* ------------------------- Commandes ------------------------- */

void choisirDebit(Moteur &m, uint32_t debit)
{
    m.debit = debit;
    m.serie.begin(debit);
    m.serie.transmitterEnable(m.oe);            // OE à 1 pendant chaque envoi, 0 sinon
}

/* Ping à tous les ID ; garde l'ID trouvé. Silencieux si rien ne répond (pour scan). */
bool chercher(Moteur &m, bool bavard)
{
    envoyer(m, ID_DIFFUSION, INST_PING, nullptr, 0);
    uint8_t id, erreur, r[3];
    const char *raison = "";
    if (recevoir(m, id, erreur, r, sizeof(r), &raison) != 3) {
        if (bavard) {
            Serial.printf("   %s : %s a %lu bauds (cable, alimentation 5 V, connecteur ?). Essayer scan.\n", m.nom,
                          raison, (unsigned long)m.debit);
        }
        return false;
    }
    m.id = id;
    Serial.printf("   %s TROUVE : ID %u, %lu bauds, modele %u, firmware %u%s\n", m.nom, id, (unsigned long)m.debit,
                  r[0] | (r[1] << 8), r[2], (erreur & 0x80) ? " (ALERTE : voir info)" : "");
    return true;
}

void scanner(Moteur &m)
{
    static const uint32_t DEBITS[] = {57600, 1000000, 115200, 2000000, 9600, 3000000, 4000000};
    const uint32_t ancien = m.debit;
    for (uint32_t d : DEBITS) {
        Serial.printf("   %lu bauds...\n", (unsigned long)d);
        choisirDebit(m, d);
        delay(5);
        if (chercher(m, false)) {
            return;
        }
    }
    choisirDebit(m, ancien);
    Serial.printf("   %s : aucune reponse a aucune vitesse. Verifier le 5 V, GND et DATA du connecteur.\n", m.nom);
}

void info(Moteur &m)
{
    struct Ligne {
        uint16_t registre;
        uint8_t taille;
        const char *nom;
    };
    static const Ligne LIGNES[] = {
        {REG_MODELE, 2, "modele"},         {REG_FIRMWARE, 1, "firmware"},   {REG_ID, 1, "ID"},
        {REG_DEBIT, 1, "vitesse bus (0 = 9600, 1 = 57600, 2 = 115200, 3 = 1M)"},
        {REG_MODE, 1, "mode (3 = position, 4 = plusieurs tours (main.cpp, rotation), 5 = force limitee)"},
        {REG_COUPLE, 1, "couple (1 = actif)"},
        {REG_PILOTAGE, 1, "drive mode (4 et plus : profil en temps, regle par main.cpp pour la rotation)"},
        {REG_LIMITE_COURANT, 2, "courant maximum du moteur (= force 100 %)"}, {REG_COURANT_MAX, 2, "force en mode 5"},
        {REG_ERREUR_MATERIEL, 1, "erreur materielle (bits : 0 tension, 2 chaleur, 3 codeur, 4 choc, 5 surcharge)"},
        {REG_VITESSE, 4, "vitesse des mouvements (x 0,229 tr/min ; 0 = maximum)"},
        {REG_TENSION, 2, "tension (x 0,1 V)"}, {REG_TEMPERATURE, 1, "temperature (C)"}};
    Serial.printf("   %s, ID %u, %lu bauds :\n", m.nom, m.id, (unsigned long)m.debit);
    for (const Ligne &l : LIGNES) {
        uint32_t v;
        if (!lire(m, l.registre, l.taille, v)) {
            return;
        }
        Serial.printf("     %-4lu %s\n", (unsigned long)v, l.nom);
    }
    uint32_t p, i;
    if (lire(m, REG_COURANT, 2, i)) {
        Serial.printf("     %-4d courant actuel (meme unite)\n", (int16_t)i);
    }
    if (lire(m, REG_POSITION, 4, p)) {
        Serial.printf("     %-4ld position (pas), soit %.1f deg\n", (long)(int32_t)p, (int32_t)p * 360.0 / PAS_PAR_TOUR);
    }
}

bool coupleActif(Moteur &m)
{
    uint32_t c = 0;
    return lire(m, REG_COUPLE, 1, c) && c == 1;
}

/* Profil en temps (réglé par main.cpp sur la rotation) : "vit" y serait une durée en ms, le
   moteur partirait à toute vitesse. Ce test ne bouge qu'avec le profil en vitesse. */
bool profilEnTemps(Moteur &m)
{
    uint32_t pilotage = 0;
    return !lire(m, REG_PILOTAGE, 1, pilotage) || (pilotage & 4);
}

/* force 50 : mode 5 (si besoin, couple coupé) et force en % du courant maximum du moteur */
void reglerForce(Moteur &m, double pourcent)
{
    uint32_t mode, limite, couple;
    if (!(lire(m, REG_MODE, 1, mode) && lire(m, REG_LIMITE_COURANT, 2, limite) && lire(m, REG_COUPLE, 1, couple))) {
        return;
    }
    if (mode != 5 && couple) {
        Serial.println("   Changer de mode demande le couple coupe : off, force, puis on");
        return;
    }
    if (mode != 5 && !ecrire(m, REG_MODE, 1, 5)) {
        return;
    }
    const uint32_t courant = (uint32_t)lround(limite * pourcent / 100.0);
    if (ecrire(m, REG_COURANT_MAX, 2, courant)) {
        Serial.printf("   %s en mode 5 : force %.0f %% (%lu sur %lu)%s\n", m.nom, pourcent, (unsigned long)courant,
                      (unsigned long)limite, pourcent > 70 ? ". Serrage long : surveiller la temperature (info)" : "");
    }
}

void modePosition(Moteur &m)
{
    if (coupleActif(m)) {
        Serial.println("   Changer de mode demande le couple coupe : off d'abord");
    } else if (ecrire(m, REG_MODE, 1, 3)) {
        Serial.printf("   %s en mode position (3), force maximale\n", m.nom);
    }
}

void mettreCouple(Moteur &m)
{
    uint32_t p, mode;
    if (!(lire(m, REG_MODE, 1, mode) && lire(m, REG_POSITION, 4, p))) {
        return;
    }
    if (mode != 3 && mode != 5) {
        Serial.printf("   Mode %lu : ce test ne travaille qu'en mode 3 (position) ou 5 (force) : off puis position\n",
                      (unsigned long)mode);
        return;
    }
    /* Profil en vitesse (main.cpp met la rotation en profil en temps) : seulement couple coupé */
    uint32_t pilotage = 0;
    if (!lire(m, REG_PILOTAGE, 1, pilotage)) {
        return;
    }
    if (pilotage & 4) {
        if (coupleActif(m)) {
            Serial.println("   Profil en temps (regle par main.cpp) : off d'abord, puis on");
            return;
        }
        if (!ecrire(m, REG_PILOTAGE, 1, pilotage & ~4UL)) {
            return;
        }
        Serial.println("   Profil remis en vitesse (main.cpp le remettra en temps)");
    }
    /* Consigne = position actuelle avant le couple : le moteur ne saute nulle part */
    if (ecrire(m, REG_CONSIGNE, 4, p) && ecrire(m, REG_VITESSE, 4, vitesse) && ecrire(m, REG_ACCELERATION, 4, ACCELERATION)
        && ecrire(m, REG_COUPLE, 1, 1)) {
        Serial.printf("   %s sous couple, tient sa position (%.1f deg)\n", m.nom, (int32_t)p * 360.0 / PAS_PAR_TOUR);
    }
}

/* Va à un angle (degrés, 0 à 360), puis attend l'arrivée */
void allerA(Moteur &m, double degres)
{
    if (!coupleActif(m)) {
        Serial.println("   Couple coupe : taper on d'abord");
        return;
    }
    if (profilEnTemps(m)) {
        Serial.println("   Profil en temps (regle par main.cpp) : off puis on d'abord");
        return;
    }
    degres = constrain(degres, 0.0, 360.0);
    const uint32_t cible = (uint32_t)constrain(lround(degres * PAS_PAR_TOUR / 360.0), 0L, 4095L);
    if (&m == &rotation) {
        uint32_t actuel = 0;
        if (!lire(m, REG_POSITION, 4, actuel)) {
            return;
        }
        if ((int32_t)actuel < 0 || (int32_t)actuel > ROT_MAX_PAS) {
            Serial.printf("   Rotation a %.1f deg : hors de 0 a %.1f deg, ce test ne la bouge pas (HOMING de main.cpp)\n",
                          (int32_t)actuel * 360.0 / PAS_PAR_TOUR, ROT_MAX_PAS * 360.0 / PAS_PAR_TOUR);
            return;
        }
        if ((int32_t)cible > ROT_MAX_PAS) {
            Serial.printf("   Rotation : %.1f deg au plus (170 deg apres le zero, a %.1f deg)\n",
                          ROT_MAX_PAS * 360.0 / PAS_PAR_TOUR, ROT_ZERO_PAS * 360.0 / PAS_PAR_TOUR);
            return;
        }
    }
    if (!(ecrire(m, REG_VITESSE, 4, vitesse) && ecrire(m, REG_CONSIGNE, 4, cible))) {
        return;
    }
    Serial.printf("   %s -> %.1f deg (%lu pas)\n", m.nom, degres, (unsigned long)cible);
    const uint32_t debut = millis();
    delay(50);
    uint32_t bouge = 1, p = 0, mode = 3;
    int32_t dernier = INT32_MAX;
    uint32_t immobileDepuis = millis();
    bool bloque = false;
    while (lire(m, REG_EN_MOUVEMENT, 1, bouge) && bouge && millis() - debut < DUREE_MOUVEMENT_MAX_MS) {
        if (!lire(m, REG_POSITION, 4, p)) {
            return;
        }
        if (abs((int32_t)p - dernier) > 2) {
            dernier = (int32_t)p;
            immobileDepuis = millis();
        } else if (millis() - immobileDepuis > ARRET_MS) {
            bloque = true;                      // arrêté avant la consigne : une pièce, ou une butée
            break;
        }
        delay(20);
    }
    uint32_t erreur = 0, courant = 0, consigneCourant = 0;
    if (lire(m, REG_POSITION, 4, p)) {
        Serial.printf("   %s en %.1f deg (%ld pas, ecart %ld) apres %lu ms%s\n", m.nom, (int32_t)p * 360.0 / PAS_PAR_TOUR,
                      (long)(int32_t)p, (long)((int32_t)p - (int32_t)cible), (unsigned long)(millis() - debut),
                      bloque ? " : BLOQUE avant la consigne" : (bouge ? " : PAS ARRIVE" : ""));
    }
    if (bloque && lire(m, REG_MODE, 1, mode) && mode == 5 && lire(m, REG_COURANT, 2, courant)
        && lire(m, REG_COURANT_MAX, 2, consigneCourant)) {
        Serial.printf("   Serre : courant %d pour une force reglee a %lu. off pour relacher.\n", abs((int16_t)courant),
                      (unsigned long)consigneCourant);
    }
    if (lire(m, REG_ERREUR_MATERIEL, 1, erreur) && erreur) {
        Serial.printf("   Erreur materielle %lu (32 = surcharge : bloque sur une butee ?) : off, puis reboot\n",
                      (unsigned long)erreur);
    }
}

void plusMoins(Moteur &m, double ecartDeg)
{
    uint32_t p;
    if (lire(m, REG_POSITION, 4, p)) {
        allerA(m, (int32_t)p * 360.0 / PAS_PAR_TOUR + ecartDeg);
    }
}

void aide()
{
    Serial.println("=== Test DYNAMIXEL XC330 : pince (Serial7, OE 30) et rotation (Serial8, OE 36) ===");
    Serial.println("pince | rot | ping | scan | info | led 1 | led 0 | on | off | a 90 | + | - | vit 20 | force 50 | position | reboot");
    Serial.printf("Moteur choisi : %s. Premier essai conseille : ping, info, led 1.\n", moteur->nom);
}

void traiter(char *ligne)
{
    Moteur &m = *moteur;
    alerteDite = false;
    char *argument = strchr(ligne, ' ');
    if (argument) {
        *argument++ = '\0';
    }
    const double valeur = argument ? atof(argument) : 0.0;
    if (strcmp(ligne, "pince") == 0 || strcmp(ligne, "rot") == 0) {
        moteur = (ligne[0] == 'p') ? &pince : &rotation;
        Serial.printf("   Moteur choisi : %s\n", moteur->nom);
    } else if (strcmp(ligne, "ping") == 0) {
        chercher(m, true);
    } else if (strcmp(ligne, "scan") == 0) {
        scanner(m);
    } else if (strcmp(ligne, "info") == 0) {
        info(m);
    } else if (strcmp(ligne, "led") == 0 && argument) {
        if (ecrire(m, REG_LED, 1, valeur != 0.0)) {
            Serial.printf("   LED %s\n", valeur != 0.0 ? "allumee" : "eteinte");
        }
    } else if (strcmp(ligne, "on") == 0) {
        mettreCouple(m);
    } else if (strcmp(ligne, "off") == 0) {
        if (ecrire(m, REG_COUPLE, 1, 0)) {
            Serial.printf("   %s libre (couple coupe)\n", m.nom);
        }
    } else if (strcmp(ligne, "a") == 0 && argument) {
        allerA(m, valeur);
    } else if (strcmp(ligne, "+") == 0 || strcmp(ligne, "-") == 0) {
        plusMoins(m, ligne[0] == '+' ? PAS_PLUS_MOINS_DEG : -PAS_PLUS_MOINS_DEG);
    } else if (strcmp(ligne, "vit") == 0 && argument && valeur >= 1 && valeur <= 100) {
        vitesse = (uint32_t)valeur;
        Serial.printf("   Vitesse %lu (%.0f deg/s) pour les prochains mouvements\n", (unsigned long)vitesse,
                      vitesse * 0.229 * 6.0);
    } else if (strcmp(ligne, "force") == 0 && argument && valeur >= 1 && valeur <= 100) {
        reglerForce(m, valeur);
    } else if (strcmp(ligne, "position") == 0) {
        modePosition(m);
    } else if (strcmp(ligne, "reboot") == 0) {
        uint8_t r[4];
        if (echanger(m, INST_REBOOT, nullptr, 0, r, sizeof(r)) >= 0) {
            delay(1000);
            Serial.printf("   %s redemarre (couple coupe)\n", m.nom);
        }
    } else {
        aide();
    }
}

void setup()
{
    Serial.begin(115200);
    const uint32_t debut = millis();
    while (!Serial && millis() - debut < 3000) {
    }
    choisirDebit(pince, DEBIT_USINE);
    choisirDebit(rotation, DEBIT_USINE);
    aide();
    delay(500);                                 // les moteurs démarrent en même temps que le Teensy
    chercher(pince, true);
    chercher(rotation, true);
}

void loop()
{
    static char ligne[48];
    static size_t n = 0;
    static char precedent = 0;
    while (Serial.available() > 0) {
        const char c = (char)tolower(Serial.read());
        const bool suiteDeCR = (c == '\n' && precedent == '\r');   // CR LF : une seule fin de ligne
        precedent = c;
        if ((c == '\n' || c == '\r') && !suiteDeCR) {
            ligne[n] = '\0';
            n = 0;
            traiter(ligne);
        } else if (c != '\n' && c != '\r' && n < sizeof(ligne) - 1) {
            ligne[n++] = c;
        }
    }
}
