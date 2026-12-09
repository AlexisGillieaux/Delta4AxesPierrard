#include <Arduino.h>

// Pilotage RS485 et protocole Z/P/J/L/OFF partagés avec l'essai USB.
void initialiserMouvements();
void lireCommandesMouvement();

Stream& liaisonCommande = Serial1;

namespace {
constexpr unsigned long DEBIT_UART = 115200;
uint8_t tamponReception[600];  // Une commande L peut contenir 32 angles.
}

void setup()
{
    Serial.begin(DEBIT_UART);  // Traces sur le port USB du Teensy.
    // RX1 = broche 0, TX1 = broche 1. Le RS485 utilise Serial2.
    Serial1.addMemoryForRead(tamponReception, sizeof(tamponReception));
    Serial1.begin(DEBIT_UART);
    initialiserMouvements();
}

void loop()
{
    lireCommandesMouvement();
}
