#include <Arduino.h>
#include <errno.h>
#include <limits.h>
#include <stdlib.h>

namespace {
constexpr unsigned long BAUD_RATE = 115200;
constexpr size_t NB_AXES = 5;
constexpr size_t MAX_POINTS = 9999;
constexpr size_t TAILLE_LIGNE = 128;

int matrice[NB_AXES][MAX_POINTS];
size_t nombrePoints = 0;
bool receptionMatrice = false;
const char* erreurMatrice = nullptr;
char ligne[TAILLE_LIGNE];
size_t longueurLigne = 0;
bool ligneInvalide = false;

void repondre(const char* message)
{
    Serial1.println(message);
    Serial.println(message);
}

void afficherMatrice()
{
    Serial.print("Matrice recue (points : ");
    Serial.print(nombrePoints);
    Serial.println(")");
    for (size_t point = 0; point < nombrePoints; ++point) {
        Serial.print(matrice[0][point]);
        for (size_t axe = 1; axe < NB_AXES; ++axe) {
            Serial.print(' ');
            Serial.print(matrice[axe][point]);
        }
        Serial.println();
    }
}

// Valider les cinq entiers avant de modifier la matrice.
bool ajouterPoint(char* texte)
{
    int valeurs[NB_AXES];
    char* curseur = texte;
    for (size_t axe = 0; axe < NB_AXES; ++axe) {
        while (*curseur == ' ' || *curseur == '\t') ++curseur;
        char* fin;
        errno = 0;
        long valeur = strtol(curseur, &fin, 10);
        if (fin == curseur || errno == ERANGE ||
            valeur < INT_MIN || valeur > INT_MAX) return false;
        if (*fin != '\0' && *fin != ' ' && *fin != '\t') return false;
        valeurs[axe] = static_cast<int>(valeur);
        curseur = fin;
    }
    while (*curseur == ' ' || *curseur == '\t') ++curseur;
    if (*curseur != '\0') return false;
    if (valeurs[4] <= 0) return false;
    for (size_t axe = 0; axe < NB_AXES; ++axe) {
        matrice[axe][nombrePoints] = valeurs[axe];
    }
    ++nombrePoints;
    return true;
}


void traiterLigne(char* texte)
{
    String commande(texte);
    commande.trim();
    if (commande.length() == 0) return;

    // Le prompt de connexion Debian peut arriver sans fin de ligne.
    if (commande == "START_MATRIX" ||
        (!receptionMatrice && commande.endsWith(" login: START_MATRIX"))) {
        nombrePoints = 0;
        erreurMatrice = nullptr;
        receptionMatrice = true;
    } else if (commande == "STOP") {
        if (receptionMatrice) nombrePoints = 0;
        receptionMatrice = false;
        repondre("STOPPED");
    } else if (receptionMatrice && commande == "END_MATRIX") {
        receptionMatrice = false;
        if (erreurMatrice) {
            nombrePoints = 0;
            repondre(erreurMatrice);
        } else if (nombrePoints == 0) {
            repondre("ERROR_EMPTY_MATRIX");
        } else {
            // Cet octet de garde protege le M si le premier octet est perdu.
            Serial1.write('\r');
            repondre("MATRIX_DONE");
            afficherMatrice();
        }
    } else if (receptionMatrice && !erreurMatrice) {
        if (nombrePoints >= MAX_POINTS) {
            erreurMatrice = "ERROR_MATRIX_FULL";
        } else if (!ajouterPoint(texte)) {
            erreurMatrice = "ERROR_EXPECTED_4_ANGLES_AND_POSITIVE_DURATION_MS";
        }
    }
}

void lireRaspberry()
{
    for (size_t lus = 0; lus < 128 && Serial1.available() > 0; ++lus) {
        const int caractere = Serial1.read();
        if (caractere == '\r' || caractere == '\n') {
            if (ligneInvalide) {
                if (receptionMatrice && !erreurMatrice) erreurMatrice = "ERR TRAME";
            } else if (longueurLigne > 0) {
                ligne[longueurLigne] = '\0';
                traiterLigne(ligne);
            }
            longueurLigne = 0;
            ligneInvalide = false;
        } else if (!ligneInvalide) {
            const bool texte = caractere == '\t' || (caractere >= ' ' && caractere <= '~');
            if (texte && longueurLigne < TAILLE_LIGNE - 1) {
                ligne[longueurLigne++] = static_cast<char>(caractere);
            } else {
                ligneInvalide = true;
            }
        }
    }
}


}

void setup()
{
    Serial.begin(BAUD_RATE);
    Serial1.begin(BAUD_RATE);  // Raspberry Pi : RX1 broche 0, TX1 broche 1
    Serial.println("UART du Teensy 4.1 initialise.");
}

void loop()
{
    lireRaspberry();
}
