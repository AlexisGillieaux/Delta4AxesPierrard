"""Fonction de communication Raspberry Pi - Teensy."""
 
from collections.abc import Iterable
import math
from numbers import Integral
 
 
__all__ = [
    "protocole_raspberry_teensy",
    "protocole_rasperry_teensy",
    "envoie_matrice",
    "fin_communication",
    "mouvementJoint",
    "mouvementLineaire",
    "ouvrirpince",
    "fermerpince",
]
 
 
def protocole_raspberry_teensy(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Vérifie que le Teensy répond sur la liaison UART."""
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port série UART, par exemple /dev/serial0.")
    if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("Le débit UART doit être un entier positif.")
    if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) or timeout_s <= 0:
        raise ValueError("Le délai d'attente doit être positif.")
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "Le protocole UART nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(b"PING\n")
            liaison.flush()
 
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
            if reponse == "OK PRET POUR COMMUNICATION":
                print("OK - Raspberry Pi prêt pour communiquer avec le Teensy.")
                return True
            if reponse:
                raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
            raise TimeoutError("Aucune réponse du Teensy. Vérifiez le câblage UART.")
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port UART {port} : {erreur}") from erreur
 
 
protocole_rasperry_teensy = protocole_raspberry_teensy
 
 
def envoie_matrice(
    matrice: Iterable[Iterable[int]],
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
    type_mouvement: str = "",
) -> bool:
    """Envoie des points [angle1, angle2, angle3, angle4, duree_ms] au Teensy."""
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port série UART, par exemple /dev/serial0.")
    if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("Le débit UART doit être un entier positif.")
    if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) or timeout_s <= 0:
        raise ValueError("Le délai d'attente doit être positif.")
    if type_mouvement not in ("", "JOINT", "LINEAIRE"):
        raise ValueError("Le type de mouvement doit être JOINT ou LINEAIRE.")
    if isinstance(matrice, (str, bytes)) or not isinstance(matrice, Iterable):
        raise ValueError("La matrice doit être une séquence de points.")
    points = list(matrice)
    if not 1 <= len(points) <= 9999:
        raise ValueError("La matrice doit contenir de 1 à 9999 points.")
 
    lignes = []
    for numero, point in enumerate(points, start=1):
        if isinstance(point, (str, bytes)) or not isinstance(point, Iterable):
            raise ValueError(f"Le point {numero} doit contenir exactement cinq entiers.")
        valeurs = list(point)
        if len(valeurs) != 5 or any(
            isinstance(valeur, bool) or not isinstance(valeur, Integral)
            for valeur in valeurs
        ):
            raise ValueError(f"Le point {numero} doit contenir exactement cinq entiers.")
        if any(valeur < -(2**31) or valeur > 2**31 - 1 for valeur in valeurs):
            raise ValueError(f"Les valeurs du point {numero} doivent tenir dans un entier 32 bits.")
        if valeurs[4] <= 0:
            raise ValueError(f"La durée du point {numero} doit être positive.")
        lignes.append(" ".join(str(int(valeur)) for valeur in valeurs))
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "L'envoi UART nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    prefixe_type = f"TYPE {type_mouvement}\n" if type_mouvement else ""
    trame = prefixe_type + "START_MATRIX\n" + "\n".join(lignes) + "\nEND_MATRIX\n"
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(trame.encode("ascii"))
            liaison.flush()
 
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
            if reponse == "MATRIX_DONE":
                print(f"Matrice envoyée : {len(lignes)} points.")
                return True
            if reponse.startswith("ERROR"):
                raise RuntimeError(f"Le Teensy a refusé la matrice : {reponse}")
            if reponse:
                raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
            raise TimeoutError("Aucune confirmation du Teensy après l'envoi de la matrice.")
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port UART {port} : {erreur}") from erreur
 
 
def fin_communication(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Envoie STOP au Teensy, attend STOPPED et ferme la liaison UART."""
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port série UART, par exemple /dev/serial0.")
    if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("Le débit UART doit être un entier positif.")
    if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) or timeout_s <= 0:
        raise ValueError("Le délai d'attente doit être positif.")
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "La fermeture de la communication nécessite pyserial "
            "(py -m pip install pyserial)."
        ) from erreur
 
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(b"STOP\n")
            liaison.flush()
 
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
            if reponse == "STOPPED":
                print("Communication terminée, le Teensy a confirmé STOP.")
                return True
            if reponse:
                raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
            raise TimeoutError("Aucune confirmation STOPPED du Teensy.")
    except TimeoutError:
        raise
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port UART {port} : {erreur}") from erreur
 
 
def mouvementJoint(
    depart: Iterable[float],
    arrivee: Iterable[float],
    vitesse_moteurs_deg_s: float,
    acceleration_moteurs_deg_s2: float,
    vitesse_axe4_deg_s: float,
    acceleration_axe4_deg_s2: float,
    dt_s: float = 0.01,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Calcule puis transmet une trajectoire articulaire au Teensy."""
    if not protocole_raspberry_teensy(port, baudrate, timeout_s):
        raise RuntimeError("Le Teensy n'est pas prêt pour la communication.")
 
    from Coords.trajectoires4Axes import jointmotangles_trapezoidal, verifier_cadre

    trajectoire, duree_s = jointmotangles_trapezoidal(
        depart,
        arrivee,
        v_max_deg_s=vitesse_moteurs_deg_s,
        a_max_deg_s2=acceleration_moteurs_deg_s2,
        v_max_axe4_deg_s=vitesse_axe4_deg_s,
        a_max_axe4_deg_s2=acceleration_axe4_deg_s2,
        dt=dt_s,
    )
    verifier_cadre(trajectoire)  # sécurité : rien n'est envoyé si la bride sort du cadre
 
    if duree_s <= 0:
        fin_communication(port, baudrate, timeout_s)
        return False
 
    pas_ms = max(1, round(duree_s * 1000 / (len(trajectoire) - 1)))
    matrice = [
        [round(float(angle)) for angle in point] + [pas_ms]
        for point in trajectoire
    ]
    envoie_matrice(matrice, port, baudrate, timeout_s, type_mouvement="JOINT")
    fin_communication(port, baudrate, timeout_s)
    return True
 
 
def mouvementLineaire(
    depart: Iterable[float],
    arrivee: Iterable[float],
    vitesse_mm_s: float,
    acceleration_mm_s2: float,
    vitesse_bras_deg_s: float,
    acceleration_bras_deg_s2: float,
    vitesse_axe4_deg_s: float,
    acceleration_axe4_deg_s2: float,
    dt_s: float = 0.01,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Calcule puis transmet une trajectoire linéaire du TCP au Teensy."""
    if not protocole_raspberry_teensy(port, baudrate, timeout_s):
        raise RuntimeError("Le Teensy n'est pas prêt pour la communication.")
 
    from Coords.trajectoires4Axes import cartesian_trapezoidal_trajectory, verifier_cadre

    trajectoire, duree_s = cartesian_trapezoidal_trajectory(
        depart,
        arrivee,
        v_max_mm_s=vitesse_mm_s,
        a_max_mm_s2=acceleration_mm_s2,
        v_max_deg_s=vitesse_bras_deg_s,
        a_max_deg_s2=acceleration_bras_deg_s2,
        v_max_axe4_deg_s=vitesse_axe4_deg_s,
        a_max_axe4_deg_s2=acceleration_axe4_deg_s2,
        dt=dt_s,
    )
    verifier_cadre(trajectoire)  # sécurité : rien n'est envoyé si la bride sort du cadre
 
    if duree_s <= 0:
        fin_communication(port, baudrate, timeout_s)
        return False
 
    pas_ms = max(1, round(duree_s * 1000 / (len(trajectoire) - 1)))
    matrice = [
        [round(float(angle)) for angle in point] + [pas_ms]
        for point in trajectoire
    ]
    envoie_matrice(matrice, port, baudrate, timeout_s, type_mouvement="LINEAIRE")
    fin_communication(port, baudrate, timeout_s)
    return True
 
 
def _commander_pince(port: str, action: str, pourcentage: int, timeout_s: float) -> None:
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port UART du Teensy, par exemple /dev/serial0.")
    if isinstance(pourcentage, bool) or not isinstance(pourcentage, int):
        raise ValueError("Le pourcentage doit être un entier de 0 à 100.")
    if not 0 <= pourcentage <= 100:
        raise ValueError("Le pourcentage doit être compris entre 0 et 100.")
    if (
        isinstance(timeout_s, bool)
        or not isinstance(timeout_s, (int, float))
        or not math.isfinite(timeout_s)
        or timeout_s <= 0
    ):
        raise ValueError("Le délai d'attente doit être un nombre positif et fini.")
 
    if not protocole_raspberry_teensy(port, 115200, timeout_s):
        raise RuntimeError("Le Teensy n'est pas prêt pour la communication.")
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "La commande de pince nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    commande = f"{action} {pourcentage}\n"
    reponse_attendue = f"OK {action} {pourcentage}"
    try:
        with serial.Serial(
            port.strip(),
            baudrate=115200,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(commande.encode("ascii"))
            liaison.flush()
 
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
            if reponse != reponse_attendue:
                if reponse.startswith("ERROR "):
                    raise RuntimeError(f"Le Teensy a refusé la commande : {reponse}")
                if reponse:
                    raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
                raise TimeoutError(
                    f"Aucune confirmation du Teensy sur {port} pour la commande {action}."
                )
    except TimeoutError:
        raise
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port série {port} : {erreur}") from erreur
    finally:
        fin_communication(port, 115200, timeout_s)
 
    print(f"Commande {action.lower()} confirmée par le Teensy ({pourcentage} %).")
 
 
def ouvrirpince(
    port: str = "/dev/serial0",
    pourcentage: int = 100,
    timeout_s: float = 2,
) -> None:
    """Vérifie la liaison, demande OPEN et termine la communication."""
    _commander_pince(port, "OPEN", pourcentage, timeout_s)
 
 
def fermerpince(
    port: str = "/dev/serial0",
    pourcentage: int = 100,
    timeout_s: float = 2,
) -> None:
    """Vérifie la liaison, demande CLOSE et termine la communication."""
    _commander_pince(port, "CLOSE", pourcentage, timeout_s)
 