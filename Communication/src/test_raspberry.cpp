/*
 * test_raspberry.cpp
 *
 * Test de la liaison Raspberry Pi <-> Teensy, sans moteur. Le Teensy répond au protocole
 * texte de Communication/fonctionrasp.py et affiche tout ce qui passe dans le moniteur
 * série du PC (USB).
 *
 * Protocole : lignes de texte ASCII terminées par \n, 115200 bauds, 8 bits, sans parité.
 * Le Python ne lit qu'UNE ligne après chaque envoi : le Teensy ne répond donc qu'une fois
 * par échange (rien pour TYPE, START_MATRIX et les points, une ligne à END_MATRIX).
 *   Raspberry -> Teensy                         Teensy -> Raspberry
 *   PING                                        OK PRET POUR COMMUNICATION
 *   TYPE JOINT  ou  TYPE LINEAIRE  (facultatif) (rien)
 *   START_MATRIX                                (rien)
 *   a1 a2 a3 a4 duree_ms   (1 à 9999 lignes)    (rien)
 *   END_MATRIX                                  MATRIX_DONE, ou ERROR... si un point est faux
 *   STOP                                        STOPPED
 *   OPEN n  ou  CLOSE n    (n = 0 à 100)        OK OPEN n  ou  OK CLOSE n, ou ERROR ...
 *   toute autre ligne                           (rien : elle est seulement affichée sur le PC)
 * Rien n'est répondu à une ligne inconnue : si la console série du Raspberry est active,
 * son invite "login:" arrive ici, et lui répondre lancerait un ping-pong sans fin.
 *
 * Moniteur du PC : chaque ligne reçue et chaque réponse, avec l'heure en ms, puis un
 * résumé de chaque matrice. Pour tester sans Raspberry, on peut taper les mêmes commandes
 * dans le moniteur : la réponse revient alors dans le moniteur.
 *
 * Câblage (les deux cartes sont en 3,3 V : liaison directe, jamais de 5 V) :
 *   Raspberry GPIO14 TXD (broche physique 8)   -> Teensy broche 0 (RX1)
 *   Raspberry GPIO15 RXD (broche physique 10)  <- Teensy broche 1 (TX1)
 *   Raspberry GND        (broche physique 6)   -- Teensy GND
 *
 * Côté Raspberry, la console série doit être coupée, sinon elle se mêle aux échanges :
 *   sudo raspi-config > Interface Options > Serial Port
 *     "login shell over serial" : No   puis   "serial port hardware enabled" : Yes
 *   puis redémarrer le Raspberry.
 *
 * Lancement : PlatformIO > PROJECT TASKS > test_raspberry > Upload and Monitor.
 */

#include <Arduino.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================ RÉGLAGES ============================ */

constexpr uint32_t DEBIT = 115200;            // même débit que fonctionrasp.py
constexpr size_t MAX_POINTS = 9999;           // même limite que fonctionrasp.py
constexpr size_t TAILLE_LIGNE = 128;          // longueur maximale d'une ligne reçue
constexpr size_t POINTS_AFFICHES = 5;         // points affichés sur le PC au début de chaque matrice
constexpr uint32_t MATRICE_MAX_MS = 5000;     // matrice abandonnée si plus rien n'arrive pendant ce temps

HardwareSerialIMXRT &raspberry = Serial1;     // RX1 = broche 0, TX1 = broche 1

/* ================================================================== */

/* Mémoire de réception en plus pour Serial1 : 8 Ko, soit 0,7 s de données à 115200 bauds.
   Une matrice arrive d'une traite : ce tampon évite d'en perdre si le Teensy est occupé
   un instant (affichage sur le PC). */
uint8_t memoireReception[8192];

enum class Source { RASPBERRY, PC };

/* Découpage en lignes de ce qui arrive sur une liaison série */
struct LecteurLigne {
    char texte[TAILLE_LIGNE];
    size_t longueur = 0;
    bool tropLongue = false;
    bool caracteresBizarres = false;          // octets qui ne sont pas du texte
};
LecteurLigne ligneRaspberry;
LecteurLigne lignePC;

/* Matrice en cours de réception */
bool receptionMatrice = false;
char typeMouvement[24] = "";                  // "JOINT", "LINEAIRE" ou "" (pas de ligne TYPE)
size_t nbPoints = 0;
char erreurMatrice[100] = "";                 // première erreur rencontrée ("" : aucune)
uint32_t debutMatriceMs = 0;
uint32_t derniereLigneMs = 0;
size_t octetsMatrice = 0;
int32_t premierPoint[5];
int32_t dernierPoint[5];
int32_t angleMin[4];
int32_t angleMax[4];
uint64_t dureeTotaleMs = 0;

bool pcConnecte = false;

/* ------------------------- Affichage sur le PC ------------------------- */

/* Une ligne dans le moniteur du PC, précédée de l'heure. Rien si le moniteur est fermé :
   sinon le Teensy attendrait que le PC lise. */
void journal(const char *format, ...)
{
    if (!Serial) {
        return;
    }
    char texte[256];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(texte, sizeof(texte), format, arguments);
    va_end(arguments);
    Serial.printf("[%8lu ms] %s\n", (unsigned long)millis(), texte);
}

void afficherBanniere()
{
    journal("=== Test liaison Raspberry Pi <-> Teensy (Serial1 : RX1 broche 0, TX1 broche 1, %lu bauds) ===",
            (unsigned long)DEBIT);
    journal("Commandes : PING | TYPE JOINT/LINEAIRE | START_MATRIX, points, END_MATRIX | STOP | OPEN n | CLOSE n");
    journal("Sans Raspberry : tapez-les ici, la réponse s'affiche ici.");
}

const char *nomSource(Source source)
{
    return source == Source::RASPBERRY ? "Pi" : "PC";
}

/* Envoie la réponse à celui qui a parlé (Raspberry ou PC) et l'affiche sur le PC */
void repondre(Source source, const char *message)
{
    if (source == Source::RASPBERRY) {
        raspberry.print(message);
        raspberry.print('\n');
        journal("Teensy -> Pi : %s", message);
    } else {
        journal("Teensy -> PC : %s", message);
    }
}

/* ------------------------- Matrice ------------------------- */

/* Lit "a1 a2 a3 a4 duree_ms" : 5 entiers sur 32 bits, durée > 0. false si la ligne est fausse. */
bool lirePoint(const char *texte, int32_t valeurs[5])
{
    const char *curseur = texte;
    for (int i = 0; i < 5; i++) {
        char *fin;
        errno = 0;
        long valeur = strtol(curseur, &fin, 10);   // saute les espaces avant le nombre
        if (fin == curseur || errno == ERANGE) {
            return false;
        }
        if (*fin != '\0' && *fin != ' ' && *fin != '\t') {
            return false;                          // ex. "12.5" ou "12a"
        }
        valeurs[i] = (int32_t)valeur;
        curseur = fin;
    }
    while (*curseur == ' ' || *curseur == '\t') {
        curseur++;
    }
    return *curseur == '\0' && valeurs[4] > 0;     // rien après les 5 nombres, durée positive
}

void commencerMatrice(Source source)
{
    receptionMatrice = true;
    nbPoints = 0;
    erreurMatrice[0] = '\0';
    octetsMatrice = 0;
    dureeTotaleMs = 0;
    debutMatriceMs = millis();
    journal("%s -> Teensy : START_MATRIX   (type : %s)", nomSource(source),
            typeMouvement[0] ? typeMouvement : "pas de ligne TYPE");
}

void ajouterPoint(Source source, const char *texte)
{
    const size_t numero = nbPoints + 1;
    if (erreurMatrice[0] != '\0') {
        nbPoints++;                                // déjà une erreur : on compte seulement les lignes
        return;
    }
    if (nbPoints >= MAX_POINTS) {
        snprintf(erreurMatrice, sizeof(erreurMatrice), "ERROR_MATRIX_FULL (plus de %u points)",
                 (unsigned)MAX_POINTS);
        journal("%s -> Teensy : point %u refusé : plus de %u points", nomSource(source),
                (unsigned)numero, (unsigned)MAX_POINTS);
        return;
    }
    int32_t v[5];
    if (!lirePoint(texte, v)) {
        snprintf(erreurMatrice, sizeof(erreurMatrice),
                 "ERROR_EXPECTED_4_ANGLES_AND_POSITIVE_DURATION_MS (point %u : %.30s)",
                 (unsigned)numero, texte);
        journal("%s -> Teensy : point %u FAUX : \"%s\" (attendu : 5 entiers, durée > 0)",
                nomSource(source), (unsigned)numero, texte);
        nbPoints++;
        return;
    }

    if (nbPoints == 0) {
        memcpy(premierPoint, v, sizeof(premierPoint));
        for (int i = 0; i < 4; i++) {
            angleMin[i] = v[i];
            angleMax[i] = v[i];
        }
    }
    for (int i = 0; i < 4; i++) {
        if (v[i] < angleMin[i]) {
            angleMin[i] = v[i];
        }
        if (v[i] > angleMax[i]) {
            angleMax[i] = v[i];
        }
    }
    memcpy(dernierPoint, v, sizeof(dernierPoint));
    dureeTotaleMs += (uint64_t)v[4];
    nbPoints++;

    if (nbPoints <= POINTS_AFFICHES) {
        journal("%s -> Teensy : point %u : %ld %ld %ld %ld  %ld ms", nomSource(source), (unsigned)nbPoints,
                (long)v[0], (long)v[1], (long)v[2], (long)v[3], (long)v[4]);
    } else if (nbPoints == POINTS_AFFICHES + 1) {
        journal("   ... (points suivants reçus sans affichage)");
    }
}

void terminerMatrice(Source source)
{
    receptionMatrice = false;
    const uint32_t dureeReceptionMs = millis() - debutMatriceMs;
    journal("%s -> Teensy : END_MATRIX", nomSource(source));

    /* La réponse d'abord, le résumé ensuite : le Python attend */
    if (erreurMatrice[0] != '\0') {
        repondre(source, erreurMatrice);
    } else if (nbPoints == 0) {
        repondre(source, "ERROR_EMPTY_MATRIX");
    } else {
        repondre(source, "MATRIX_DONE");
        journal("   Résumé : %u points, type %s, durée du mouvement %lu ms",
                (unsigned)nbPoints, typeMouvement[0] ? typeMouvement : "non donné",
                (unsigned long)dureeTotaleMs);
        journal("   Premier point : %ld %ld %ld %ld  %ld ms", (long)premierPoint[0], (long)premierPoint[1],
                (long)premierPoint[2], (long)premierPoint[3], (long)premierPoint[4]);
        journal("   Dernier point : %ld %ld %ld %ld  %ld ms", (long)dernierPoint[0], (long)dernierPoint[1],
                (long)dernierPoint[2], (long)dernierPoint[3], (long)dernierPoint[4]);
        journal("   Angles min    : %ld %ld %ld %ld", (long)angleMin[0], (long)angleMin[1],
                (long)angleMin[2], (long)angleMin[3]);
        journal("   Angles max    : %ld %ld %ld %ld", (long)angleMax[0], (long)angleMax[1],
                (long)angleMax[2], (long)angleMax[3]);
    }
    journal("   Matrice reçue en %lu ms (%u octets)", (unsigned long)dureeReceptionMs,
            (unsigned)octetsMatrice);
    if (source == Source::RASPBERRY && dureeReceptionMs > 1500) {
        journal("   ATTENTION : proche de la limite de 2 s du Python (write_timeout) : matrice trop longue");
    }
    typeMouvement[0] = '\0';                       // le TYPE ne vaut que pour cette matrice
}

/* ------------------------- Pince ------------------------- */

void commanderPince(Source source, const char *texte)
{
    const bool ouvrir = strncmp(texte, "OPEN ", 5) == 0;
    const char *action = ouvrir ? "OPEN" : "CLOSE";
    const char *nombre = texte + (ouvrir ? 5 : 6);
    char *fin;
    errno = 0;
    long pourcentage = strtol(nombre, &fin, 10);
    while (*fin == ' ' || *fin == '\t') {
        fin++;
    }
    char reponse[64];
    if (fin == nombre || *fin != '\0' || errno == ERANGE || pourcentage < 0 || pourcentage > 100) {
        snprintf(reponse, sizeof(reponse), "ERROR %s : POURCENTAGE ENTRE 0 ET 100 ATTENDU", action);
    } else {
        snprintf(reponse, sizeof(reponse), "OK %s %ld", action, pourcentage);
    }
    repondre(source, reponse);
    journal("   (test : aucune pince n'est commandée)");
}

/* ------------------------- Lignes reçues ------------------------- */

void traiterLigne(Source source, char *texte)
{
    /* Enlève les espaces au début et à la fin */
    while (*texte == ' ' || *texte == '\t') {
        texte++;
    }
    size_t longueur = strlen(texte);
    while (longueur > 0 && (texte[longueur - 1] == ' ' || texte[longueur - 1] == '\t')) {
        texte[--longueur] = '\0';
    }
    if (longueur == 0) {
        return;
    }
    derniereLigneMs = millis();

    if (receptionMatrice) {
        octetsMatrice += longueur + 1;
        if (strcmp(texte, "END_MATRIX") == 0) {
            terminerMatrice(source);
        } else if (strcmp(texte, "STOP") == 0) {
            journal("%s -> Teensy : STOP   (matrice abandonnée après %u lignes)", nomSource(source),
                    (unsigned)nbPoints);
            receptionMatrice = false;
            typeMouvement[0] = '\0';
            repondre(source, "STOPPED");
        } else {
            ajouterPoint(source, texte);
        }
        return;
    }

    if (strcmp(texte, "PING") == 0) {
        journal("%s -> Teensy : PING", nomSource(source));
        repondre(source, "OK PRET POUR COMMUNICATION");
    } else if (strncmp(texte, "TYPE ", 5) == 0) {
        snprintf(typeMouvement, sizeof(typeMouvement), "%.23s", texte + 5);   // coupé à 23 caractères
        journal("%s -> Teensy : %s   (noté, pas de réponse : la matrice suit)", nomSource(source), texte);
        if (strcmp(typeMouvement, "JOINT") != 0 && strcmp(typeMouvement, "LINEAIRE") != 0) {
            journal("   ATTENTION : type inconnu (attendu JOINT ou LINEAIRE)");
        }
    } else if (strcmp(texte, "START_MATRIX") == 0) {
        commencerMatrice(source);
    } else if (strcmp(texte, "STOP") == 0) {
        journal("%s -> Teensy : STOP", nomSource(source));
        typeMouvement[0] = '\0';
        repondre(source, "STOPPED");
    } else if (strncmp(texte, "OPEN ", 5) == 0 || strncmp(texte, "CLOSE ", 6) == 0) {
        journal("%s -> Teensy : %s", nomSource(source), texte);
        commanderPince(source, texte);
    } else {
        journal("%s -> Teensy : \"%s\"   (pas une commande : ignorée, pas de réponse)", nomSource(source), texte);
        if (strstr(texte, "login") != nullptr) {
            journal("   -> la console série du Raspberry est active : la couper (raspi-config, voir en tête du fichier)");
        }
    }
}

/* Lit tout ce qui est arrivé sur une liaison et traite chaque ligne complète */
void lireLiaison(Stream &liaison, LecteurLigne &l, Source source)
{
    while (liaison.available() > 0) {
        const int c = liaison.read();
        if (c == '\n' || c == '\r') {
            if (l.tropLongue) {
                journal("%s -> Teensy : ligne de plus de %u caractères, ignorée", nomSource(source),
                        (unsigned)(TAILLE_LIGNE - 1));
                if (receptionMatrice && erreurMatrice[0] == '\0') {
                    snprintf(erreurMatrice, sizeof(erreurMatrice), "ERROR_LINE_TOO_LONG (point %u)",
                             (unsigned)(nbPoints + 1));
                }
            } else if (l.longueur > 0) {
                l.texte[l.longueur] = '\0';
                if (l.caracteresBizarres) {
                    journal("   (octets qui ne sont pas du texte remplacés par '?' : débit différent ou masse non reliée ?)");
                }
                traiterLigne(source, l.texte);
            }
            l.longueur = 0;
            l.tropLongue = false;
            l.caracteresBizarres = false;
        } else if (l.longueur < TAILLE_LIGNE - 1) {
            const bool texte = c == '\t' || (c >= ' ' && c <= '~');
            if (!texte) {
                l.caracteresBizarres = true;
            }
            l.texte[l.longueur++] = texte ? (char)c : '?';
        } else {
            l.tropLongue = true;
        }
    }
}

/* ------------------------- Programme ------------------------- */

void setup()
{
    Serial.begin(115200);                          // USB vers le PC
    raspberry.begin(DEBIT);                        // 8 bits, sans parité, 1 bit de stop
    raspberry.addMemoryForRead(memoireReception, sizeof(memoireReception));

    /* Le Raspberry peut parler sans le PC : on n'attend le moniteur que 2 s au plus */
    const uint32_t debut = millis();
    while (!Serial && millis() - debut < 2000) {
    }
}

void loop()
{
    /* Moniteur du PC qui vient de s'ouvrir : rappel des commandes */
    const bool pc = (bool)Serial;
    if (pc && !pcConnecte) {
        afficherBanniere();
    }
    pcConnecte = pc;

    lireLiaison(raspberry, ligneRaspberry, Source::RASPBERRY);
    lireLiaison(Serial, lignePC, Source::PC);

    if (receptionMatrice && millis() - derniereLigneMs > MATRICE_MAX_MS) {
        receptionMatrice = false;
        typeMouvement[0] = '\0';
        journal("Matrice abandonnée : END_MATRIX pas reçu après %lu ms sans données (%u lignes reçues)",
                (unsigned long)MATRICE_MAX_MS, (unsigned)nbPoints);
    }
}
