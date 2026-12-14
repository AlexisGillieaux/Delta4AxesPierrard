"""Fonction de communication Raspberry Pi - Teensy."""
import trajectoires4Axes
from trajectoires4Axes import *
from collections.abc import Iterable
import math
from numbers import Integral, Real
longueur_outil_mm = 130  # longueur par défaut de l'outil (mm) PINCE=13 CM , outil= 8
_Z_MIN_MM = -601.0+longueur_outil_mm
_Z_MAX_MM = -250.0
_AXE4_MIN_DEG = -175.1
_AXE4_MAX_DEG = 175.1

__all__ = [
    "protocole_raspberry_teensy",
    "protocole_rasperry_teensy",
    "attendre_confirmation",
    "envoie_matrice",
    "fin_communication",
    "homing",
    "attendre_fin_mouvement",
    "start",
    "stop",
    "set_homing",
    "getposition",
    "creer_repere_utilisateur",
    "utiliser_repere",
    "repere_actif",
    "creer_repere_outil",
    "utiliser_outil",
    "outil_actif",
    "mouvementJoint",
    "mouvement_point_joint",
    "mouvementLineaire",
    "mouvement_point_lineaire",
    "mouvement_point_joint_x",
    "mouvement_point_joint_y",
    "mouvement_point_joint_z",
    "mouvement_point_joint_axe4",
    "mouvement_point_lineaire_x",
    "mouvement_point_lineaire_y",
    "mouvement_point_lineaire_z",
    "mouvement_point_lineaire_axe4",
    "ouvrirpince",
    "fermerpince",
    "desalimenter_servos",
    "alimenter_servos",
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
    """Envoie des angles moteurs (centièmes de degré) après validation de chaque pose XYZ."""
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
    points_valides = []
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
        points_valides.append(valeurs)
        lignes.append(" ".join(str(int(valeur)) for valeur in valeurs))

    _verifier_matrice_action(points_valides)
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "L'envoi UART nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    prefixe_type = f"TYPE {type_mouvement}\n" if type_mouvement else ""
    trame = prefixe_type + "START_MATRIX\n" + "\n".join(lignes) + "\nEND_MATRIX\n"
    # Une longue matrice met plus de timeout_s à partir (10 bits par octet sur la liaison)
    duree_envoi_s = len(trame) * 10 / baudrate
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s + duree_envoi_s,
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
 
 
def _interroger_teensy(
    commande: str,
    port: str,
    baudrate: int,
    timeout_s: float,
) -> str:
    """Envoie une commande et retourne la réponse du Teensy, qui n'est ni vide ni une erreur."""
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port série UART, par exemple /dev/serial0.")
    if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("Le débit UART doit être un entier positif.")
    if (
        isinstance(timeout_s, bool)
        or not isinstance(timeout_s, (int, float))
        or not math.isfinite(timeout_s)
        or timeout_s <= 0
    ):
        raise ValueError("Le délai d'attente doit être un nombre positif et fini.")
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "La commande nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(f"{commande}\n".encode("ascii"))
            liaison.flush()
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port UART {port} : {erreur}") from erreur
 
    if reponse.startswith("ERROR"):
        raise RuntimeError(f"Le Teensy a refusé la commande : {reponse}")
    if not reponse:
        raise TimeoutError(f"Aucune confirmation du Teensy pour la commande {commande}.")
    return reponse
 
 
 
 
 
 
def _envoyer_commande_teensy(
    commande: str,
    reponse_attendue: str,
    port: str,
    baudrate: int,
    timeout_s: float,
) -> bool:
    reponse = _interroger_teensy(commande, port, baudrate, timeout_s)
    if reponse != reponse_attendue:
        raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
    return True
 
 
def homing(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 10,
) -> bool:
    """Demande au Teensy le homing et attend la fin de son mouvement.

    Le Teensy remet d'abord sous couple les bras coupés par stop() (environ 2 s), la pince et
    l'axe 4 coupés par stop() ou desalimenter_servos(). Les bras vont à la pose de homing et
    l'axe 4 à 0 (ou au rz donné à set_homing()).
    """
    resultat = _envoyer_commande_teensy(
        "HOMING", "MATRIX_DONE", port, baudrate, timeout_s
    )
    if not resultat:
        return False
    attendre_fin_mouvement()
    print("Homing terminé.")
    return resultat
 
 
def attendre_fin_mouvement(
    timeout_s: float = 120,
) -> bool:
    """Attend que le robot ait fini tous ses mouvements, même ceux d'un autre programme.
 
    Le Teensy répond MOTION_DONE à WAIT_MOTION dès que le robot est arrivé. RuntimeError si
    un mouvement a échoué, TimeoutError si rien n'est fini après timeout_s.
    """
    return _envoyer_commande_teensy(
        "WAIT_MOTION", "MOTION_DONE", "/dev/serial0", 115200, timeout_s
    )
 
 
def set_homing(
    x_mm: Real,
    y_mm: Real,
    z_mm: Real,
    alpha_deg: Real,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Envoie [x, y, z, alpha] au Teensy, qui doit répondre ``HOMING_SET``.
 
    z doit rester dans la zone d'action [_Z_MIN_MM, _Z_MAX_MM]. Toujours dans le repère robot et
    pour la bride, même si le repère utilisateur ou un outil est actif.
    """
    pose = (x_mm, y_mm, z_mm, alpha_deg)
    if any(isinstance(valeur, bool) or not isinstance(valeur, Real) for valeur in pose):
        raise ValueError("La pose de homing doit contenir quatre nombres réels.")
    pose = tuple(float(valeur) for valeur in pose)
    if not all(math.isfinite(valeur) for valeur in pose):
        raise ValueError("Les quatre valeurs de la pose de homing doivent être finies.")
    _verifier_limite_z(pose[2], "la coordonnée z du centre de homing")
    pose = _verifier_limite_xy(pose, "la pose du centre de homing")
 
    # Le Teensy reçoit l'angle du moteur 4 (θ4), comme dans les matrices
    theta4 = float(trajectoires4Axes.tf.axe4_inverse(pose[3]))
    arguments = " ".join(format(valeur, ".15g") for valeur in (*pose[:3], theta4))
    resultat = _envoyer_commande_teensy(
        f"SET_HOMING {arguments}",
        "HOMING_SET",
        port,
        baudrate,
        timeout_s,
    )
    print(f"Nouveau centre de homing défini : {pose}.")
    return resultat
 
 
def getposition(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
    repere: str | None = None,
    outil: str | None = None,
) -> tuple[float, float, float, float]:
    """Demande la position instantanée et retourne (x, y, z, rz).

    Le Teensy répond POSITION x y z θ4 (bride, repère robot) ; rz est calculé depuis θ4.
    repere : "robot", "utilisateur", ou None pour le repère actif (voir utiliser_repere).
    outil : "bride", "outil" (pointe de l'outil), ou None pour l'outil actif (voir utiliser_outil).
    """
    user_frame = _repere_choisi(repere, port, baudrate, timeout_s)
    tool_frame = _outil_choisi(outil, port, baudrate, timeout_s)
    if not isinstance(port, str) or not port.strip():
        raise ValueError("Indiquez le port série UART, par exemple /dev/serial0.")
    if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("Le débit UART doit être un entier positif.")
    if (
        isinstance(timeout_s, bool)
        or not isinstance(timeout_s, (int, float))
        or not math.isfinite(timeout_s)
        or timeout_s <= 0
    ):
        raise ValueError("Le délai d'attente doit être un nombre positif et fini.")
 
    try:
        import serial
    except ImportError as erreur:
        raise RuntimeError(
            "La lecture de position nécessite pyserial (py -m pip install pyserial)."
        ) from erreur
 
    try:
        with serial.Serial(
            port.strip(),
            baudrate=baudrate,
            timeout=timeout_s,
            write_timeout=timeout_s,
        ) as liaison:
            liaison.reset_input_buffer()
            liaison.write(b"GETPOSITION\n")
            liaison.flush()
            reponse = liaison.readline().decode("ascii", errors="replace").strip()
    except serial.SerialException as erreur:
        raise RuntimeError(f"Impossible d'utiliser le port UART {port} : {erreur}") from erreur
 
    if reponse.startswith("ERROR"):
        raise RuntimeError(f"Le Teensy n'a pas pu lire la position : {reponse}")
    position = _decoder_position(reponse)
    if tool_frame is not None:
        position = tuple(float(v) for v in trajectoires4Axes.tf.poses4_flange_to_tool(position, tool_frame))

    if user_frame is None:
        return position
    return tuple(float(v) for v in trajectoires4Axes.tf.poses4_base_to_user(position, user_frame))
 
 
def _decoder_position(reponse: str) -> tuple[float, float, float, float]:
    elements = reponse.split()
    if not elements:
        raise TimeoutError("Aucune position reçue du Teensy.")
    if elements[0] != "POSITION" or len(elements) not in (4, 5):
        if reponse:
            raise RuntimeError(f"Réponse inattendue du Teensy : {reponse}")
        raise TimeoutError("Aucune position reçue du Teensy.")
    try:
        position = (
            float(elements[1]),
            float(elements[2]),
            float(elements[3]),
            float(trajectoires4Axes.tf.axe4_direct(float(elements[4])))
            if len(elements) == 5
            else 0.0,
        )
    except ValueError as erreur:
        raise RuntimeError(f"Position invalide reçue du Teensy : {reponse}") from erreur
    if not all(math.isfinite(valeur) for valeur in position):
        raise RuntimeError(f"Position non finie reçue du Teensy : {reponse}")
    return position


# ---------------------------------------------------------------------------
# Repère utilisateur (méthode 2 points)
#
# Repère robot : celui par défaut, centré sur la base. Repère utilisateur : calculé à partir de
# 2 points donnés (origine et direction X), Z vertical vers le haut, Y perpendiculaire à X.
# C'est le Teensy qui garde le repère et qui sait lequel est actif : les programmes suivants les
# retrouvent, jusqu'au redémarrage du Teensy (repère robot). La conversion se fait ici.
# ---------------------------------------------------------------------------
 
 
def _lire_repere(port: str, baudrate: int, timeout_s: float) -> tuple[str, list[float] | None]:
    """Demande au Teensy le repère actif et la pose [x, y, z, rz] du repère utilisateur (ou None)."""
    reponse = _interroger_teensy("GET_FRAME", port, baudrate, timeout_s)
    noms = {"ROBOT": "robot", "USER": "utilisateur"}
    elements = reponse.split()
    try:
        if len(elements) not in (2, 6) or elements[0] != "FRAME":
            raise ValueError
        actif = noms[elements[1]]
        pose = [float(element) for element in elements[2:]] or None
        if not all(map(math.isfinite, pose or [])) or (actif == "utilisateur" and pose is None):
            raise ValueError
    except (KeyError, ValueError) as erreur:
        # Surtout pas de retour silencieux au repère robot : le robot irait ailleurs
        raise RuntimeError(f"Repère invalide reçu du Teensy : {reponse}") from erreur
    return actif, pose
 
 
def _repere_choisi(repere: str | None, port: str, baudrate: int, timeout_s: float):
    """Le repère utilisateur à appliquer (RigidTransform), ou None pour le repère robot."""
    if repere not in (None, "robot", "utilisateur"):
        raise ValueError('Le repère doit être "robot" ou "utilisateur".')
    if repere == "robot":
        return None
    actif, pose = _lire_repere(port, baudrate, timeout_s)
    if (repere or actif) == "robot":
        return None
    if pose is None:
        raise RuntimeError("Aucun repère utilisateur : le créer avec creer_repere_utilisateur().")
    return trajectoires4Axes.tf.user_frame_from_pose(pose)
 
 
def _vers_repere_robot(
    depart: Iterable[float],
    arrivee: Iterable[float],
    repere: str | None,
    port: str,
    baudrate: int,
    timeout_s: float,
    outil: str | None = None,
):
    """Convertit le départ et l'arrivée d'un mouvement dans le repère robot.

    Retourne (départ, arrivée, repère outil ou None). Avec un outil, départ et arrivée sont
    ceux de la pointe ; la zone d'action est vérifiée sur la bride correspondante.
    """
    tf = trajectoires4Axes.tf
    user_frame = _repere_choisi(repere, port, baudrate, timeout_s)
    tool_frame = _outil_choisi(outil, port, baudrate, timeout_s)
    if user_frame is not None:
        voulue = tuple(arrivee)
        depart, arrivee = tf.poses4_user_to_base(tuple(depart), user_frame), tf.poses4_user_to_base(voulue, user_frame)
        print(
            f"Repère utilisateur : arrivée {_texte_xyz(voulue)}, "
            f"soit {_texte_xyz(arrivee)} dans le repère robot."
        )
    depart, arrivee = tuple(float(v) for v in depart), tuple(float(v) for v in arrivee)
    if tool_frame is None:
        return _verifier_limite_xy(depart, "le départ"), _verifier_limite_xy(arrivee, "l'arrivée"), None
    if len(depart) < 4 or len(arrivee) < 4:
        raise ValueError("Avec un outil, le départ et l'arrivée doivent contenir [x, y, z, rz].")
    bride_depart, bride_arrivee = tf.poses4_tool_to_flange([depart[:4], arrivee[:4]], tool_frame)
    print(f"Outil : arrivée de la pointe {_texte_xyz(arrivee)}, soit la bride en {_texte_xyz(bride_arrivee)}.")
    _verifier_limite_xy(bride_depart, "la bride au départ")
    _verifier_limite_xy(bride_arrivee, "la bride à l'arrivée")
    return depart, arrivee, tool_frame
 
 
def _texte_xyz(pose: Iterable[float]) -> str:
    return "(" + ", ".join(f"{valeur:.1f}" for valeur in tuple(pose)[:3]) + ")"
 
 
def creer_repere_utilisateur(
    origine: Iterable[float],
    point_x: Iterable[float],
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Crée le repère utilisateur à partir de 2 points, sans aucun mouvement du robot.
 
    origine : origine du repère ; point_x : un point sur son axe X, côté positif (seule sa
    direction compte, pas sa distance ni sa hauteur). Ce sont des positions [x, y, z] dans le
    repère ROBOT. Le Teensy garde ce repère : les mouvements suivants l'utilisent, même dans un
    autre programme.
    """
    tf = trajectoires4Axes.tf
    user_frame = tf.calibrate_user_frame_2points(tuple(origine), tuple(point_x))
    o, x = tf.poses4_user_to_base([[0, 0, 0], [1, 0, 0]], user_frame)
    rz = math.degrees(math.atan2(x[1] - o[1], x[0] - o[0]))
    arguments = " ".join(format(valeur, ".15g") for valeur in (*o, rz))
    _envoyer_commande_teensy(f"SET_FRAME {arguments}", "FRAME_SET", port, baudrate, timeout_s)
    print(
        f"Repère utilisateur gardé par le Teensy et actif : origine {_texte_xyz(o)} dans le repère "
        f"robot, axe X tourné de {rz:.1f}° par rapport à celui du robot."
    )
    return True
 
 
def utiliser_repere(
    repere: str,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Choisit le repère des prochains mouvements et de getposition() : "robot" ou "utilisateur".
 
    Le Teensy garde ce choix, même pour un autre programme.
    """
    noms = {"robot": "ROBOT", "utilisateur": "USER"}
    if repere not in noms:
        raise ValueError('Le repère doit être "robot" ou "utilisateur".')
    _envoyer_commande_teensy(f"USE_FRAME {noms[repere]}", "FRAME_USED", port, baudrate, timeout_s)
    print(f"Repère actif : {repere}.")
    return True
 
 
def repere_actif(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> str:
    """Demande au Teensy le repère actif : "robot" ou "utilisateur"."""
    return _lire_repere(port, baudrate, timeout_s)[0]


# ---------------------------------------------------------------------------
# Repère outil (méthode 3 points) : la pointe de l'outil touche le même point fixe avec 3 rotations
# rz différentes de la bride. Le plateau ne tourne qu'autour de Z : cela donne le décalage (x, y)
# de la pointe, sa longueur (z) se mesure à la règle. Comme le repère utilisateur, c'est le Teensy
# qui le garde (jusqu'à son redémarrage) et qui sait s'il est actif ; la conversion se fait ici.
# ---------------------------------------------------------------------------

_ECART_ROTATIONS_OUTIL_MIN_DEG = 30.0   # rz trop proches : décalage de l'outil trop imprécis


def _lire_outil(port: str, baudrate: int, timeout_s: float) -> tuple[str, list[float] | None]:
    """Demande au Teensy l'outil actif ("bride" ou "outil") et le décalage [x, y, z] de l'outil (ou None)."""
    reponse = _interroger_teensy("GET_TOOL", port, baudrate, timeout_s)
    noms = {"BRIDE": "bride", "OUTIL": "outil"}
    elements = reponse.split()
    try:
        if len(elements) not in (2, 5) or elements[0] != "TOOL":
            raise ValueError
        actif = noms[elements[1]]
        decalage = [float(element) for element in elements[2:]] or None
        if not all(map(math.isfinite, decalage or [])) or (actif == "outil" and decalage is None):
            raise ValueError
    except (KeyError, ValueError) as erreur:
        # Pas de retour silencieux à la bride : le robot irait ailleurs
        raise RuntimeError(f"Outil invalide reçu du Teensy : {reponse}") from erreur
    return actif, decalage


def _outil_choisi(outil: str | None, port: str, baudrate: int, timeout_s: float):
    """Le repère outil à appliquer (RigidTransform), ou None pour la bride."""
    if outil not in (None, "bride", "outil"):
        raise ValueError('L\'outil doit être "bride" ou "outil".')
    if outil == "bride":
        return None
    actif, decalage = _lire_outil(port, baudrate, timeout_s)
    if (outil or actif) == "bride":
        return None
    if decalage is None:
        raise RuntimeError("Aucun outil : le créer avec creer_repere_outil().")
    return trajectoires4Axes.tf.tool_frame_from_pose(decalage)


def creer_repere_outil(
    pose1: Iterable[float],
    pose2: Iterable[float],
    pose3: Iterable[float],
    longueur_outil_mm: Real,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> tuple[float, float, float]:
    """Crée le repère outil par la méthode 3 points, sans aucun mouvement du robot.

    pose1, pose2, pose3 : poses [x, y, z, rz] de la BRIDE dans le repère robot, relevées avec
    getposition(repere="robot", outil="bride") pendant que la pointe de l'outil touche le même
    point fixe, avec 3 rotations rz bien différentes (ex. -90, 0 et 90°).
    longueur_outil_mm : distance de la bride à la pointe, mesurée à la règle (positive vers le bas).

    Le Teensy garde l'outil et le rend actif : getposition() et les mouvements suivants portent
    sur la pointe, même dans un autre programme. Retourne le décalage (x, y, z) de la pointe dans
    le repère de la bride (mm).
    """
    tf = trajectoires4Axes.tf
    poses = []
    for numero, pose in enumerate((pose1, pose2, pose3), start=1):
        try:
            valeurs = [float(valeur) for valeur in pose]
        except (TypeError, ValueError) as erreur:
            raise ValueError(f"La pose {numero} doit contenir [x, y, z, rz].") from erreur
        if len(valeurs) != 4 or not all(map(math.isfinite, valeurs)):
            raise ValueError(f"La pose {numero} doit contenir quatre nombres finis [x, y, z, rz].")
        poses.append(valeurs)
    if isinstance(longueur_outil_mm, bool) or not isinstance(longueur_outil_mm, Real) or not math.isfinite(longueur_outil_mm):
        raise ValueError("La longueur de l'outil doit être un nombre fini (mm).")
    rotations = [pose[3] for pose in poses]
    if max(rotations) - min(rotations) < _ECART_ROTATIONS_OUTIL_MIN_DEG:
        raise ValueError(
            f"Les 3 rotations rz ({', '.join(f'{rz:g}' for rz in rotations)}°) sont trop proches : "
            f"il faut au moins {_ECART_ROTATIONS_OUTIL_MIN_DEG:g}° entre la plus petite et la plus "
            f"grande (ex. -90, 0 et 90°)."
        )

    tool_frame = tf.calibrate_tool_frame(poses, -float(longueur_outil_mm))
    decalage = tuple(float(v) for v in tf.poses4_flange_to_tool([0, 0, 0, 0], tool_frame)[:3])
    # Qualité : la pointe calculée pour chaque pose devrait tomber sur le même point
    pointes = tf.poses4_flange_to_tool(poses, tool_frame)
    centre = [sum(p[k] for p in pointes) / 3 for k in range(3)]
    ecart_xy = max(math.hypot(p[0] - centre[0], p[1] - centre[1]) for p in pointes)
    ecart_z = max(p[2] for p in pointes) - min(p[2] for p in pointes)

    arguments = " ".join(format(valeur, ".15g") for valeur in decalage)
    _envoyer_commande_teensy(f"SET_TOOL {arguments}", "TOOL_SET", port, baudrate, timeout_s)
    print(
        f"Outil gardé par le Teensy et actif : pointe à x {decalage[0]:.2f}, y {decalage[1]:.2f}, "
        f"z {decalage[2]:.2f} mm de la bride. Les 3 poses visent le même point à {ecart_xy:.2f} mm "
        f"près en x, y (écart de hauteur {ecart_z:.2f} mm)."
    )
    if ecart_xy > 2 or ecart_z > 2:
        print("ATTENTION : poses peu précises (plus de 2 mm) : refaire les relevés si possible.")
    return decalage


def utiliser_outil(
    outil: str,
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Choisit ce que suivent les prochains mouvements et getposition() : "bride" ou "outil".

    Le Teensy garde ce choix, même pour un autre programme.
    """
    noms = {"bride": "BRIDE", "outil": "OUTIL"}
    if outil not in noms:
        raise ValueError('L\'outil doit être "bride" ou "outil".')
    _envoyer_commande_teensy(f"USE_TOOL {noms[outil]}", "TOOL_USED", port, baudrate, timeout_s)
    print(f"Outil actif : {outil}.")
    return True


def outil_actif(
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> str:
    """Demande au Teensy l'outil actif : "bride" ou "outil"."""
    return _lire_outil(port, baudrate, timeout_s)[0]
 
 
def _verifier_limite_xy(point: Iterable[float], nom: str) -> tuple[float, ...]:
    try:
        valeurs = tuple(float(valeur) for valeur in point)
    except (TypeError, ValueError, OverflowError) as erreur:
        raise ValueError(f"{nom} doit contenir les coordonnées x, y et z.") from erreur
    if len(valeurs) < 3:
        raise ValueError(f"{nom} doit contenir les coordonnées x, y et z.")
 
    x, y = valeurs[:2]
    if not (
        math.isfinite(x)
        and math.isfinite(y)
        and x**2 + y**2 <= 250**2
    ):
        raise ValueError(
            f"Les deux premières coordonnées de {nom} doivent vérifier x² + y² <= 250² mm² "
            f"dans le repère robot (reçu x = {x:.1f}, y = {y:.1f})."
        )
    _verifier_limite_z(valeurs[2], nom)
    return valeurs
 
 
def _verifier_limite_z(z_mm: float, nom: str) -> float:
    if not math.isfinite(z_mm) or not _Z_MIN_MM <= z_mm <= _Z_MAX_MM:
        raise ValueError(
            f"La coordonnée z de {nom} doit être comprise entre "
            f"{_Z_MIN_MM:g} et {_Z_MAX_MM:g} mm."
        )
    return z_mm


def _verifier_matrice_action(points: Iterable[Iterable[int]]) -> None:
    angles = [[valeur / 100 for valeur in point[:4]] for point in points]
    poses = trajectoires4Axes.DeltaForward4(angles)
    for numero, pose in enumerate(poses, start=1):
        try:
            _verifier_limite_xy(pose, f"le point {numero} de la matrice")
        except ValueError as erreur:
            raise ValueError(
                f"Le point {numero} de la matrice sort de la zone d'action : {erreur}"
            ) from erreur


def _verifier_vitesse_mm_s(vitesse_mm_s: Real) -> float:
    if (
        isinstance(vitesse_mm_s, bool)
        or not isinstance(vitesse_mm_s, Real)
        or not math.isfinite(vitesse_mm_s)
        or not 1 <= vitesse_mm_s <= 250
    ):
        raise ValueError("La vitesse linéaire doit être comprise entre 1 et 250 mm/s.")
    return float(vitesse_mm_s)


def _verifier_acceleration_mm_s2(acceleration_mm_s2: Real) -> float:
    if (
        isinstance(acceleration_mm_s2, bool)
        or not isinstance(acceleration_mm_s2, Real)
        or not math.isfinite(acceleration_mm_s2)
        or not 1 <= acceleration_mm_s2 <= 1000
    ):
        raise ValueError(
            "L'accélération linéaire doit être comprise entre 1 et 1000 mm/s²."
        )
    return float(acceleration_mm_s2)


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
    repere: str | None = None,
    outil: str | None = None,
) -> bool:
    """Calcule puis transmet une trajectoire articulaire au Teensy.

    depart et arrivee sont dans le repère "robot", "utilisateur", ou actif si repere vaut None,
    pour la "bride", la pointe de l'"outil", ou l'outil actif si outil vaut None.
    """
    depart, arrivee, tool_frame = _vers_repere_robot(depart, arrivee, repere, port, baudrate, timeout_s, outil)
 
    if not protocole_raspberry_teensy(port, baudrate, timeout_s):
        raise RuntimeError("Le Teensy n'est pas prêt pour la communication.")
 
    from trajectoires4Axes import jointmotangles_trapezoidal
 
    trajectoire, duree_s = jointmotangles_trapezoidal(
        depart,
        arrivee,
        v_max_deg_s=vitesse_moteurs_deg_s,
        a_max_deg_s2=acceleration_moteurs_deg_s2,
        v_max_axe4_deg_s=vitesse_axe4_deg_s,
        a_max_axe4_deg_s2=acceleration_axe4_deg_s2,
        dt=dt_s,
        tool_frame=tool_frame,
    )

    if duree_s <= 0:
        fin_communication(port, baudrate, timeout_s)
        return False

    pas_ms = max(1, round(duree_s * 1000 / (len(trajectoire) - 1)))
    matrice = [
        [round(float(angle*100)) for angle in point] + [pas_ms]
        for point in trajectoire
    ]
    envoie_matrice(matrice, port, baudrate, timeout_s, type_mouvement="JOINT")
    fin_communication(port, baudrate, timeout_s)
    return True
 
 
def mouvement_point_joint(point: Iterable[float]) -> bool:
    """Lit la position courante puis effectue un déplacement articulaire vers le point."""
    attendre_fin_mouvement()
    a = getposition()
    b = list(a)
    return mouvementJoint(
        depart=[b[0], b[1], b[2], b[3]],
        arrivee=point,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        dt_s=0.1,
        acceleration_axe4_deg_s2=80,
    )
 
 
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
    repere: str | None = None,
    outil: str | None = None,
) -> bool:
    """Calcule puis transmet une trajectoire linéaire du TCP au Teensy.

    depart et arrivee sont dans le repère "robot", "utilisateur", ou actif si repere vaut None,
    pour la "bride", la pointe de l'"outil", ou l'outil actif si outil vaut None. Avec un outil,
    c'est la pointe qui va en ligne droite.
    """
    vitesse_mm_s = _verifier_vitesse_mm_s(vitesse_mm_s)
    acceleration_mm_s2 = _verifier_acceleration_mm_s2(acceleration_mm_s2)
    depart, arrivee, tool_frame = _vers_repere_robot(depart, arrivee, repere, port, baudrate, timeout_s, outil)
 
    if not protocole_raspberry_teensy(port, baudrate, timeout_s):
        raise RuntimeError("Le Teensy n'est pas prêt pour la communication.")
 
    from trajectoires4Axes import cartesian_trapezoidal_trajectory
 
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
        tool_frame=tool_frame,
    )

    if duree_s <= 0:
        fin_communication(port, baudrate, timeout_s)
        return False

    pas_ms = max(1, round(duree_s * 1000 / (len(trajectoire) - 1)))
    matrice = [
        [round(float(angle*100)) for angle in point] + [pas_ms]
        for point in trajectoire
    ]
    envoie_matrice(matrice, port, baudrate, timeout_s, type_mouvement="LINEAIRE")
    fin_communication(port, baudrate, timeout_s)
    return True
 
 
def mouvement_point_lineaire(
    point: Iterable[float],
    vitesse_mm_s: float = 100,
) -> bool:
    """Lit la position courante puis rejoint le point en mouvement linéaire."""
    attendre_fin_mouvement()
    return mouvementLineaire(
        depart=getposition(),
        arrivee=point,
        vitesse_mm_s=vitesse_mm_s,
        acceleration_mm_s2=1000,
        vitesse_bras_deg_s=80,
        acceleration_bras_deg_s2=100,
        vitesse_axe4_deg_s=80,
        acceleration_axe4_deg_s2=100,
    )
 
 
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
 
    # Le robot doit être arrivé : les mouvements rendent la main dès leur lancement
    attendre_fin_mouvement()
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


_SERVOS = {"tous": "TOUS", "pince": "PINCE", "axe4": "AXE4"}


def _nom_servos(moteur: str) -> str:
    if moteur not in _SERVOS:
        raise ValueError('Le moteur doit être "tous", "pince" ou "axe4".')
    return _SERVOS[moteur]


def desalimenter_servos(
    moteur: str = "tous",
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Coupe le couple de la pince et/ou de l'axe 4 (moteur : "tous", "pince" ou "axe4").

    Attend d'abord que le robot soit arrivé. Les servos deviennent libres : la pince lâche ce
    qu'elle tient, le plateau se tourne à la main. Les bras restent sous couple. Ils restent
    coupés jusqu'à alimenter_servos(), start() ou homing() (et ouvrirpince() / fermerpince()
    pour la pince). stop() les coupe aussi.
    """
    nom = _nom_servos(moteur)
    attendre_fin_mouvement()
    _envoyer_commande_teensy(f"SERVO_OFF {nom}", "SERVO_OFF_DONE", port, baudrate, timeout_s)
    print(f"Couple coupé : {moteur}.")
    return True


def alimenter_servos(
    moteur: str = "tous",
    port: str = "/dev/serial0",
    baudrate: int = 115200,
    timeout_s: float = 2,
) -> bool:
    """Remet sous couple la pince et/ou l'axe 4 (moteur : "tous", "pince" ou "axe4"), là où ils sont."""
    nom = _nom_servos(moteur)
    _envoyer_commande_teensy(f"SERVO_ON {nom}", "SERVO_ON_DONE", port, baudrate, timeout_s)
    print(f"Sous couple : {moteur}.")
    return True
   
def attendre_confirmation(message: str = "Confirmez-vous cette action ?") -> None:
    """Bloque la suite du programme jusqu'à une confirmation explicite ``yes``."""
    if not isinstance(message, str) or not message.strip():
        raise ValueError("Le message de confirmation doit être une chaîne non vide.")
 
    reponse = input(f"{message} Tapez 'yes' pour continuer : ")
    if reponse.strip().casefold() != "yes":
        raise RuntimeError("Action annulée : la confirmation explicite 'yes' est requise.")
   
def deplacement_complet_lineaire(
    matrice_points: Iterable[Iterable[float]],
) -> bool:
    """Suit une matrice de poses [x, y, z, rz] par segments linéaires.
 
    La première ligne est la pose de départ déjà atteinte par le robot; chaque
    ligne suivante est une cible. Aucun dialogue ni confirmation utilisateur
    n'est demandé.
    """
    if isinstance(matrice_points, (str, bytes)) or not isinstance(
        matrice_points, Iterable
    ):
        raise ValueError("La matrice doit contenir au moins deux poses.")
 
    poses = []
    for numero, point in enumerate(matrice_points, start=1):
        if isinstance(point, (str, bytes)) or not isinstance(point, Iterable):
            raise ValueError(f"La pose {numero} doit contenir [x, y, z, rz].")
        valeurs = list(point)
        if len(valeurs) != 4 or any(
            isinstance(valeur, bool) or not isinstance(valeur, Real)
            for valeur in valeurs
        ):
            raise ValueError(f"La pose {numero} doit contenir quatre nombres [x, y, z, rz].")
        pose = tuple(float(valeur) for valeur in valeurs)
        if not all(math.isfinite(valeur) for valeur in pose):
            raise ValueError(f"Les coordonnées de la pose {numero} doivent être finies.")
        poses.append(pose)
 
    if len(poses) < 2:
        raise ValueError("La matrice doit contenir au moins deux poses.")
 
    mouvement_effectue = False
    for numero, (depart, arrivee) in enumerate(zip(poses, poses[1:]), start=1):
        if depart == arrivee:
            continue
        print(f"Segment linéaire {numero}/{len(poses) - 1}.")
        resultat = mouvementLineaire(
            depart=depart,
            arrivee=arrivee,
            vitesse_mm_s=100,
            acceleration_mm_s2=60,
            vitesse_bras_deg_s=60,
            acceleration_bras_deg_s2=60,
            vitesse_axe4_deg_s=60,
            acceleration_axe4_deg_s2=80,
        )
        if not resultat:
            raise RuntimeError(f"Le segment linéaire {numero} n'a pas été effectué.")
        mouvement_effectue = True
 
    print("Déplacement linéaire complet terminé.")
    return mouvement_effectue
 
def deplacement_complet_joint(
    matrice_points: Iterable[Iterable[float]],
) -> bool:
    """Suit une matrice de poses [x, y, z, rz] par segments articulaires.
 
    La première ligne est la pose de départ déjà atteinte par le robot; chaque
    ligne suivante est une cible. Aucun dialogue ni confirmation utilisateur
    n'est demandé.
    """
    if isinstance(matrice_points, (str, bytes)) or not isinstance(
        matrice_points, Iterable
    ):
        raise ValueError("La matrice doit contenir au moins deux poses.")
 
    poses = []
    for numero, point in enumerate(matrice_points, start=1):
        if isinstance(point, (str, bytes)) or not isinstance(point, Iterable):
            raise ValueError(f"La pose {numero} doit contenir [x, y, z, rz].")
        valeurs = list(point)
        if len(valeurs) != 4 or any(
            isinstance(valeur, bool) or not isinstance(valeur, Real)
            for valeur in valeurs
        ):
            raise ValueError(f"La pose {numero} doit contenir quatre nombres [x, y, z, rz].")
        pose = tuple(float(valeur) for valeur in valeurs)
        if not all(math.isfinite(valeur) for valeur in pose):
            raise ValueError(f"Les coordonnées de la pose {numero} doivent être finies.")
        poses.append(pose)
 
    if len(poses) < 2:
        raise ValueError("La matrice doit contenir au moins deux poses.")
 
    mouvement_effectue = False
    for numero, (depart, arrivee) in enumerate(zip(poses, poses[1:]), start=1):
        if depart == arrivee:
            continue
        print(f"Segment joint {numero}/{len(poses) - 1}.")
        resultat = mouvementJoint(
            depart=depart,
            arrivee=arrivee,
            vitesse_moteurs_deg_s=60,
            acceleration_moteurs_deg_s2=60,
            vitesse_axe4_deg_s=60,
            acceleration_axe4_deg_s2=80,
        )
        if not resultat:
            raise RuntimeError(f"Le segment joint {numero} n'a pas été effectué.")
        mouvement_effectue = True
 
    print("Déplacement articulaire complet terminé.")
    return mouvement_effectue
 
def _position_cible_relative(
    n_mm: Real,
    axe: int,
) -> tuple[tuple[float, float, float, float], list[float]]:
    if (
        isinstance(n_mm, bool)
        or not isinstance(n_mm, Real)
        or not math.isfinite(n_mm)
    ):
        raise ValueError("Le déplacement doit être un nombre réel fini en millimètres.")
 
    attendre_fin_mouvement()
    depart = getposition()
    arrivee = list(depart)
    arrivee[axe] += float(n_mm)
    return depart, arrivee
 
 
def _mouvement_relatif_joint(n_mm: Real, axe: int) -> bool:
    depart, arrivee = _position_cible_relative(n_mm, axe)
    return mouvementJoint(
        depart=depart,
        arrivee=arrivee,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        dt_s=0.1,
    )
 
 
def mouvement_point_joint_x(n_mm: Real) -> bool:
    """Déplace le robot de n_mm sur l'axe X en mouvement articulaire."""
    return _mouvement_relatif_joint(n_mm, 0)
 
 
def mouvement_point_joint_y(n_mm: Real) -> bool:
    """Déplace le robot de n_mm sur l'axe Y en mouvement articulaire."""
    return _mouvement_relatif_joint(n_mm, 1)
 
 
def mouvement_point_joint_z(n_mm: Real) -> bool:
    """Déplace le robot de n_mm sur l'axe Z en mouvement articulaire."""
    return _mouvement_relatif_joint(n_mm, 2)
 
 
def _position_cible_relative_axe4(
    n_deg: Real,
) -> tuple[tuple[float, float, float, float], list[float]]:
    if (
        isinstance(n_deg, bool)
        or not isinstance(n_deg, Real)
        or not math.isfinite(n_deg)
    ):
        raise ValueError("La rotation doit être un nombre réel fini en degrés.")

    attendre_fin_mouvement()
    depart = getposition(repere="robot")
    if not _AXE4_MIN_DEG <= depart[3] <= _AXE4_MAX_DEG:
        raise ValueError(
            f"La rotation actuelle de l'axe 4 ({depart[3]:g}°) est hors limites "
            f"[{_AXE4_MIN_DEG:g}°, {_AXE4_MAX_DEG:g}°]."
        )
    arrivee = list(depart)
    arrivee[3] += float(n_deg)
    if not _AXE4_MIN_DEG <= arrivee[3] <= _AXE4_MAX_DEG:
        raise ValueError(
            f"La rotation demandée ({arrivee[3]:g}°) dépasserait les limites "
            f"[{_AXE4_MIN_DEG:g}°, {_AXE4_MAX_DEG:g}°]."
        )
    return depart, arrivee


def mouvement_point_joint_axe4(n_deg: Real) -> bool:
    """Tourne l'axe 4 de n_deg en mouvement articulaire, entre -170° et +170°."""
    depart, arrivee = _position_cible_relative_axe4(n_deg)
    return mouvementJoint(
        depart=depart,
        arrivee=arrivee,
        vitesse_moteurs_deg_s=60,
        acceleration_moteurs_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        dt_s=0.1,
        repere="robot",
    )


def _mouvement_relatif_lineaire(
    n_mm: Real,
    axe: int,
    vitesse_mm_s: Real,
) -> bool:
    vitesse_mm_s = _verifier_vitesse_mm_s(vitesse_mm_s)
    depart, arrivee = _position_cible_relative(n_mm, axe)
    return mouvementLineaire(
        depart=depart,
        arrivee=arrivee,
        vitesse_mm_s=float(vitesse_mm_s),
        acceleration_mm_s2=60,
        vitesse_bras_deg_s=60,
        acceleration_bras_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
    )
 
 
def mouvement_point_lineaire_axe4(n_deg: Real) -> bool:
    """Tourne l'axe 4 de n_deg en mouvement linéaire, entre -170° et +170°."""
    depart, arrivee = _position_cible_relative_axe4(n_deg)
    return mouvementLineaire(
        depart=depart,
        arrivee=arrivee,
        vitesse_mm_s=100,
        acceleration_mm_s2=60,
        vitesse_bras_deg_s=60,
        acceleration_bras_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
    )


def mouvement_point_lineaire_x(n_mm: Real, vitesse_mm_s: Real = 100) -> bool:
    """Déplace le robot de n_mm sur l'axe X en mouvement linéaire."""
    return _mouvement_relatif_lineaire(n_mm, 0, vitesse_mm_s)
 
 
def mouvement_point_lineaire_y(n_mm: Real, vitesse_mm_s: Real = 100) -> bool:
    """Déplace le robot de n_mm sur l'axe Y en mouvement linéaire."""
    return _mouvement_relatif_lineaire(n_mm, 1, vitesse_mm_s)
 
 
def mouvement_point_lineaire_z(n_mm: Real, vitesse_mm_s: Real = 100) -> bool:
    """Déplace le robot de n_mm sur l'axe Z en mouvement linéaire."""
    return _mouvement_relatif_lineaire(n_mm, 2, vitesse_mm_s)
 
 
def start() -> bool:
    """Remet sous couple les moteurs coupés (bras, pince, axe 4), puis homing : axe 4 à 0."""
    return homing()
 
 
def stop() -> bool:
    """Fait le homing, rejoint la pose de repos et demande l'arrêt après ce mouvement.

    À l'arrivée, le Teensy coupe le couple des bras, de la pince et de l'axe 4 ; start() les
    remet sous couple.

    Le firmware doit répondre à WAIT_MOTION par MOTION_DONE et à STOP_AFTER_MOVE
    par STOP_QUEUED. STOP_AFTER_MOVE doit couper les moteurs seulement après la
    fin du mouvement en cours. Le Teensy refuse de couper si le plateau s'arrête
    au-dessus de z = -390 (ARRET_Z_MAX_MM dans main.cpp). z = -395 : hauteur de repos avec la
    pince. Toujours pour la bride, même si un outil est actif.
    """
    protocole_raspberry_teensy()  # erreur si déjà arrêté : homing() remettrait les moteurs en marche
    if not homing():
        return False

    attendre_fin_mouvement()
    depart = getposition(repere="robot", outil="bride")
    mouvement_effectue = mouvementLineaire(
        depart=depart,
        arrivee=(0, 0, _Z_MIN_MM+0.5, 0),
        vitesse_mm_s=100,
        acceleration_mm_s2=60,
        vitesse_bras_deg_s=60,
        acceleration_bras_deg_s2=60,
        vitesse_axe4_deg_s=60,
        acceleration_axe4_deg_s2=80,
        repere="robot",
        outil="bride",
    )
    if not mouvement_effectue:
        return False
 
    return _envoyer_commande_teensy(
        "STOP_AFTER_MOVE",
        "STOP_QUEUED",
        "/dev/serial0",
        115200,
        2,
    )
 
 