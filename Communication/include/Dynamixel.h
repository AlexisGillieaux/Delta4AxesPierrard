/*
 * Dynamixel.h : un servo DYNAMIXEL de la série X (XC330) sur son propre bus TTL demi-duplex,
 * protocole 2.0. Même protocole que src/test_dynamixel.cpp (vérifié sur les exemples du manuel
 * ROBOTIS), mis en bibliothèque pour main.cpp : pince et 4e axe.
 *
 * Le bus passe par un SN74LVC2G241 : broche OE à 1 pour parler, à 0 pour écouter. Le Teensy la
 * pilote tout seul pendant chaque envoi (transmitterEnable).
 */
#pragma once
#include <Arduino.h>

namespace DXL {
/* Registres de la série X (adresse) ; taille en octets en commentaire */
constexpr uint16_t PILOTAGE = 10;               // 1 : Drive Mode (EEPROM). Bit 2 : profil en temps,
                                                // VITESSE et ACCELERATION sont alors des durées (ms)
constexpr uint16_t MODE = 11;                   // 1 : 3 = position, 5 = position avec courant limité
constexpr uint16_t LIMITE_COURANT = 38;         // 2 : courant maximum du moteur (EEPROM)
constexpr uint16_t COUPLE = 64;                 // 1
constexpr uint16_t ERREUR_MATERIEL = 70;        // 1 : bits 0 tension, 2 chaleur, 3 codeur, 4 choc, 5 surcharge
constexpr uint16_t COURANT_MAX = 102;           // 2 : Goal Current, la force en mode 5
constexpr uint16_t ACCELERATION = 108;          // 4 : Profile Acceleration
constexpr uint16_t VITESSE = 112;               // 4 : Profile Velocity (x 0,229 tr/min)
constexpr uint16_t CONSIGNE = 116;              // 4 : Goal Position
constexpr uint16_t EN_MOUVEMENT = 122;          // 1
constexpr uint16_t POSITION = 132;              // 4 : Present Position (4096 pas par tour)
constexpr uint16_t TEMPERATURE = 146;           // 1 : °C
}  // namespace DXL

class Dynamixel {
public:
    Dynamixel(HardwareSerialIMXRT &serie, uint8_t brocheOE) : serie_(serie), oe_(brocheOE) {}

    void begin(uint32_t debit);
    /* Ping à tous les ID (un seul moteur sur le bus) : garde l'ID qui répond */
    bool ping(uint16_t &modele);
    bool lire(uint16_t registre, uint8_t taille, uint32_t &valeur);
    bool ecrire(uint16_t registre, uint8_t taille, uint32_t valeur);

    uint8_t id = 1;
    const char *erreur() const { return erreur_; }       // raison du dernier échec
    bool alerte() const { return alerte_; }              // le moteur signale une erreur matérielle

private:
    void envoyer(uint8_t id, uint8_t instruction, const uint8_t *params, size_t n);
    int recevoir(uint8_t &id, uint8_t &erreur, uint8_t *params, size_t max);
    int echanger(uint8_t instruction, const uint8_t *params, size_t n, uint8_t *reponse, size_t max);

    HardwareSerialIMXRT &serie_;
    uint8_t oe_;
    const char *erreur_ = "";
    bool alerte_ = false;
};
