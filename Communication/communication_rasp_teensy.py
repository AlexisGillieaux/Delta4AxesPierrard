import time
import serial


PORT = "/dev/serial0"
BAUD_RATE = 115200
MATRIX_RESPONSE_TIMEOUT = 10.0


def send_coordinate(connection, coordinate, duration_ms):
    """Envoie une coordonnée 3D, son angle et sa durée au Teensy."""
    if len(coordinate) != 4:
        raise ValueError("La coordonnée doit contenir x, y, z et l'angle")

    if duration_ms <= 0:
        raise ValueError("duration_ms doit être supérieur à zéro")

    x, y, z, angle = coordinate
    message = f"{x} {y} {z} {angle} {duration_ms}\n"
    connection.write(message.encode("ascii"))
    connection.flush()
    print(f"Pi -> Teensy : {message.strip()}")


def send_coordinates(connection, coordinates):
    """Envoie une matrice et attend que le Teensy termine son mouvement."""
    connection.write(b"START_MATRIX\n")
    for coordinate, duration_ms in coordinates:
        send_coordinate(connection, coordinate, duration_ms)
    connection.write(b"END_MATRIX\n")
    connection.flush()

    deadline = time.monotonic() + MATRIX_RESPONSE_TIMEOUT
    original_timeout = connection.timeout
    try:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"Aucune réponse MATRIX_DONE après {MATRIX_RESPONSE_TIMEOUT:g} secondes"
                )

            connection.timeout = (
                min(original_timeout, remaining)
                if original_timeout is not None
                else remaining
            )
            response = connection.readline().decode("ascii", errors="replace").strip()
            if response == "MATRIX_DONE":
                print("Teensy -> Pi : MATRIX_DONE")
                return
            if response:
                print(f"Teensy -> Pi : {response}")
    finally:
        connection.timeout = original_timeout


def main():
    with serial.Serial(PORT, BAUD_RATE, timeout=0.1) as connection:
        time.sleep(2)
        connection.reset_input_buffer()
        message_number = 0
        last_send = 0.0

        print(f"UART actif sur {PORT} ({BAUD_RATE} bauds). Ctrl+C pour quitter.")

        try:
            while True:
                now = time.monotonic()
                if now - last_send >= 1.0:
                    message_number += 1

                    send_coordinates(connection, [
                        ((10, 20, 30, 45), 2000),
                        ((40, 50, 60, 90), 1000),
                        ((70, 80, 90, 135), 1500),
                        ((10, 20, 30, 45), 2000),
                        ((40, 50, 60, 90), 1000),
                        ((70, 80, 90, 135), 1500),
                        ((10, 20, 30, 45), 2000),
                        ((40, 50, 60, 90), 1000),
                        ((70, 80, 90, 135), 1500),
                    ])
                    last_send = now

                response = connection.readline().decode("ascii", errors="replace").strip()
                if response:
                    print(f"Teensy -> Pi : {response}")
        except KeyboardInterrupt:
            print("\nCommunication arrêtée.")


if __name__ == "__main__":
    main
    ()