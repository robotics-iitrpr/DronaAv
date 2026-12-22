import socket
from typing import Optional, Sequence, Union

PORT = 23
CAMERA_PORT = 9060
CAMERA_IP_ADDRESS = '192.168.0.1'


def connectSock(
    ip_address: str, port: int = PORT, timeout: float = 5.0
) -> Optional[socket.socket]:
    """Create a per-instance TCP socket connection to a Pluto flight controller."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(timeout)

    try:
        sock.connect((ip_address, int(port)))
        sock.settimeout(1.0)
        print(f'Connected to Pluto at {ip_address}:{port}')
        return sock
    except OSError as exc:
        print(f'Cannot connect to Pluto at {ip_address}:{port}: {exc}')
        try:
            sock.close()
        except OSError:
            pass
        return None


def writeSock(
    sock: Optional[socket.socket], data: Union[bytes, bytearray, Sequence[int]]
) -> int:
    """Write an entire MSP packet atomically to a per-instance Pluto socket."""
    if sock is None:
        return -1
    try:
        payload = bytes(data)
        sock.sendall(payload)
        return len(payload)
    except OSError as exc:
        print(f'Error while writing to socket: {exc}')
        return -1


def readSock(sock: Optional[socket.socket], count: int) -> bytes:
    """Read up to count bytes from a per-instance Pluto socket."""
    if sock is None:
        raise ConnectionError('Pluto socket is not initialized')
    try:
        data = sock.recv(count)
        if not data:
            raise ConnectionError('Pluto disconnected')
        return data
    except socket.timeout:
        return b''
    except OSError as exc:
        raise ConnectionError(f'Error while reading from Pluto: {exc}') from exc
