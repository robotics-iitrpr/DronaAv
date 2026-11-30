import socket
from typing import Any

from plutodrone.Common import readSock

IDLE = 0
HEADER_START = 1
HEADER_M = 2
HEADER_ARROW = 3
HEADER_SIZE = 4
HEADER_CMD = 5
HEADER_ERR = 6


class Communication:
    """Per-instance MultiWii Serial Protocol (MSP v1) byte-stream frame decoder."""

    def __init__(self, protocol: Any, sock: socket.socket) -> None:
        self.protocol = protocol
        self.sock = sock
        self.c_state = IDLE
        self.err_rcvd = False
        self.checksum = 0
        self.offset = 0
        self.data_size = 0
        self.cmd = 0

    def reset_parser(self) -> None:
        self.c_state = IDLE
        self.err_rcvd = False
        self.checksum = 0
        self.offset = 0
        self.data_size = 0
        self.cmd = 0

    def feed_byte(self, byte_val: int) -> bool:
        """Feed one unsigned byte into the MSP state machine; returns True on valid frame."""
        c = byte_val & 0xFF
        if self.c_state == IDLE:
            self.c_state = HEADER_START if c == ord('$') else IDLE
        elif self.c_state == HEADER_START:
            self.c_state = HEADER_M if c == ord('M') else IDLE
        elif self.c_state == HEADER_M:
            if c == ord('>'):
                self.c_state = HEADER_ARROW
            elif c == ord('!'):
                self.c_state = HEADER_ERR
            else:
                self.reset_parser()
        elif self.c_state in (HEADER_ARROW, HEADER_ERR):
            self.err_rcvd = (self.c_state == HEADER_ERR)
            self.data_size = c
            self.offset = 0
            self.checksum = c
            self.c_state = HEADER_SIZE
        elif self.c_state == HEADER_SIZE:
            self.cmd = c
            self.checksum ^= c
            self.c_state = HEADER_CMD
        elif self.c_state == HEADER_CMD:
            if self.offset < self.data_size:
                self.checksum ^= c
                if self.offset < len(self.protocol.inputBuffer):
                    self.protocol.inputBuffer[self.offset] = c
                self.offset += 1
            else:
                valid = (self.checksum & 0xFF) == c and not self.err_rcvd
                cmd = self.cmd
                size = self.data_size
                self.reset_parser()
                if valid:
                    self.protocol.bufferIndex = 0
                    self.protocol.evaluateCommand(cmd, size)
                    return True
        return False

    def readFrame(self) -> bool:
        """Read available bytes from the Pluto TCP socket and decode MSP frames."""
        data = readSock(self.sock, 64)
        if not data:
            return False
        decoded_any = False
        for byte_val in data:
            if self.feed_byte(byte_val):
                decoded_any = True
        return decoded_any
