"""Configurer un variateur A6-RS depuis le PC via Modbus RTU."""

import argparse
import struct
import time


REG_MODE = 0x0000
REG_SERVO_ON = 0x0411
REG_FONCTION_DI5 = 0x0410
REG_STOCKAGE = 0x0A05
REG_ETAT_SERVO = 0x410A


def crc16(trame):
    crc = 0xFFFF
    for octet in trame:
        crc ^= octet
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return struct.pack("<H", crc)


def transaction(liaison, adresse, fonction, registre, valeur):
    requete = struct.pack(">BBHH", adresse, fonction, registre, valeur)
    time.sleep(max(0.00175, 38.5 / liaison.baudrate))
    liaison.reset_input_buffer()
    liaison.write(requete + crc16(requete))
    liaison.flush()

    entete = liaison.read(2)
    if len(entete) != 2:
        raise RuntimeError("Le variateur n’a pas renvoyé un en-tête complet.")
    if entete[0] != adresse or entete[1] not in (fonction, fonction | 0x80):
        raise RuntimeError("Adresse ou fonction Modbus inattendue.")
    longueur = 3 if entete[1] & 0x80 else (5 if fonction == 3 else 6)
    suite = liaison.read(longueur)
    if len(suite) != longueur:
        raise RuntimeError("Réponse Modbus incomplète.")
    reponse = entete + suite
    if crc16(reponse[:-2]) != reponse[-2:]:
        raise RuntimeError("CRC invalide dans la réponse Modbus.")
    if entete[1] & 0x80:
        raise RuntimeError(f"Exception Modbus 0x{suite[0]:02X}.")
    if fonction == 3 and suite[0] == 2:
        return int.from_bytes(suite[1:3], "big")
    if fonction != 6 or reponse[:-2] != requete:
        raise RuntimeError("Le variateur a renvoyé des données inattendues.")


def mode_position(liaison, adresse):
    if transaction(liaison, adresse, 3, REG_STOCKAGE, 1) != 0:
        raise RuntimeError("C0A.05 doit être à 0 pour éviter les écritures en EEPROM.")
    if transaction(liaison, adresse, 3, REG_FONCTION_DI5, 1) != 1:
        raise RuntimeError("C04.10 doit être à 1 pour commander S-ON via Modbus.")

    transaction(liaison, adresse, 6, REG_SERVO_ON, 0)
    limite = time.monotonic() + 1
    while transaction(liaison, adresse, 3, REG_ETAT_SERVO, 1) != 1:
        if time.monotonic() >= limite:
            raise RuntimeError("Le variateur n’a pas confirmé la désactivation du servo.")
        time.sleep(0.01)

    transaction(liaison, adresse, 6, REG_MODE, 0)
    if transaction(liaison, adresse, 3, REG_MODE, 1) != 0:
        raise RuntimeError("Le variateur n’a pas confirmé le mode position.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="COMx ou socket://IP:PORT (RTU transparent)")
    parser.add_argument("--adresse", type=int, required=True, help="Adresse Modbus du variateur")
    parser.add_argument("--debit", type=int, required=True, help="Débit RS-485 du variateur")
    args = parser.parse_args()
    if not 1 <= args.adresse <= 247 or args.debit <= 0:
        parser.error("L’adresse doit être comprise entre 1 et 247 et le débit doit être positif.")

    try:
        import serial
    except ImportError:
        parser.exit(1, "Installe pyserial avec : py -m pip install pyserial\n")

    try:
        with serial.serial_for_url(args.port, args.debit, timeout=0.5, write_timeout=1) as liaison:
            mode_position(liaison, args.adresse)
    except (RuntimeError, OSError, ValueError) as erreur:
        parser.exit(1, f"Erreur : {erreur}\n")

    print(f"Variateur {args.adresse} en mode position. Servo désactivé.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
