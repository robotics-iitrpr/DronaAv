import socket
import errno

PORT = 23


def connectSock(ip_address):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(7)

    try:
        sock.connect((ip_address, PORT))
        sock.settimeout(None)
        print(f"Connected to Pluto at {ip_address}:{PORT}")
        return sock

    except socket.error as e:
        print(f"Cannot connect to Pluto at {ip_address}:{PORT}: {e}")
        sock.close()
        return None


def writeSock(sock, data):
    try:
        sock.sendall(bytes(data))
        return len(data)

    except (socket.error, OSError) as e:
        print(f"Error while writing to socket: {e}")
        return -1


def readSock(sock, count):
    try:
        data = sock.recv(count)

        if not data:
            raise ConnectionError("Pluto disconnected")

        return data

    except (socket.error, OSError) as e:
        raise ConnectionError(f"Error while reading from Pluto: {e}") from e