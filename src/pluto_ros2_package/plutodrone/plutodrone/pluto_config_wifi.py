import socket
import time
import getpass


# ==================================================
# PLUTO CONFIGURATION
# ==================================================

AP_IP = "192.168.4.1"
PORT = 23


# ==================================================
# CONNECT TO PLUTO
# ==================================================

def connect_pluto():

    print(f"\nConnecting to Pluto at {AP_IP}:{PORT}...")

    try:

        sock = socket.create_connection(
            (AP_IP, PORT),
            timeout=5
        )

        print("Successfully connected to Pluto!")

        return sock

    except OSError as e:

        print(f"Connection failed: {e}")

        return None


# ==================================================
# SEND AT COMMAND
# ==================================================

def send_command(sock, command, display_command=None):

    print(f"\nSending command: {display_command or command}")

    try:

        sock.sendall((command + "\r\n").encode())

        time.sleep(1)

        sock.settimeout(2)

        response = b""

        while True:

            try:

                data = sock.recv(1024)

                if not data:
                    break

                response += data

            except socket.timeout:
                break

        result = response.decode(
            errors="replace"
        ).strip()

        print(
            "Pluto response:",
            result if result else "No response"
        )

        return result

    except OSError as e:

        print("Command transmission failed:", e)

        return ""


# ==================================================
# CONFIGURE WIFI
# ==================================================

def configure_sta(sock):

    print("\n========== STA CONFIGURATION ==========")

    ssid = input("\nEnter Wi-Fi SSID: ").strip()

    password = getpass.getpass(
        "Enter Wi-Fi password: "
    )

    if not ssid or not password:

        print("\nSSID and password cannot be empty.")

        return False

    if " " in ssid:

        print(
            "\nSSID contains spaces. "
            "The current AT command format may not support it."
        )

        return False

    # ----------------------------------------------
    # Enter AT command mode
    # ----------------------------------------------

    response = send_command(
        sock,
        "+++AT"
    )

    if "OK" not in response.upper():

        print("\nCould not enter AT command mode.")

        return False

    # ----------------------------------------------
    # Configure hotspot credentials
    # ----------------------------------------------

    response = send_command(
        sock,
        f"+++AT STA {ssid} {password}",
        f"+++AT STA {ssid} <hidden>"
    )

    if "OK" not in response.upper():

        print("\nSTA configuration was not acknowledged.")

        return False

    print("\nHotspot credentials accepted by Pluto.")

    # ----------------------------------------------
    # Set operating mode
    # ----------------------------------------------

    response = send_command(
        sock,
        "+++AT MODE 3"
    )

    if "OK" not in response.upper():

        print("\nMode change was not acknowledged.")

        return False

    print("\nPluto accepted MODE 3.")

    print("\nConfiguration commands accepted successfully.")

    return True


# ==================================================
# MAIN
# ==================================================

def main():

    print("\n====================================")

    print("       PLUTO WIFI CONFIGURATOR")

    print("====================================")

    print("\nMake sure:")

    print("1. Pluto is powered ON.")

    print("2. Laptop is connected to ESP_125A37.")

    # ----------------------------------------------
    # Connect to Pluto AP
    # ----------------------------------------------

    sock = connect_pluto()

    if sock is None:

        print("\nUnable to connect to Pluto.")

        return

    try:

        configured = configure_sta(sock)

    finally:

        sock.close()

    if not configured:

        print("\nWi-Fi configuration was not completed.")

        return

    # ----------------------------------------------
    # Network switching instructions
    # ----------------------------------------------

    print("\n====================================")

    print("       NETWORK CONFIGURATION")

    print("====================================")

    print("\nPluto has accepted your hotspot credentials.")

    print("\nNow perform these steps:")

    print("1. Keep your phone hotspot ON.")

    print("2. Wait for Pluto to connect to your hotspot.")

    print("3. Connect your laptop to the SAME hotspot.")

    input(
        "\nPress ENTER after connecting "
        "your laptop to the phone hotspot..."
    )

    print("\n====================================")

    print("       CONFIGURATION COMPLETED")

    print("====================================")

    print("\nNext steps:")

    print("1. Check Pluto's IP address in your phone's hotspot settings.")

    print("2. Open Common.py.")

    print("3. Update IP_ADDRESS with Pluto's current IP.")

    print("4. Keep PORT = 23.")

    print("\nPluto Wi-Fi configuration process completed!")


# ==================================================
# ENTRY POINT
# ==================================================

if __name__ == "__main__":

    main()