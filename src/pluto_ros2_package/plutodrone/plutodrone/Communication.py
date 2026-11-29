from plutodrone.Common import readSock


IDLE = 0
HEADER_START = 1
HEADER_M = 2
HEADER_ARROW = 3
HEADER_SIZE = 4
HEADER_CMD = 5
HEADER_ERR = 6


class Communication:

    def __init__(self, protocol, sock):

        self.protocol = protocol
        self.sock = sock

        # Independent parser state
        self.c_state = IDLE
        self.err_rcvd = False
        self.checksum = 0
        self.offset = 0
        self.data_size = 0
        self.cmd = 0

    def reset_parser(self):
        self.c_state = IDLE
        self.err_rcvd = False
        self.checksum = 0
        self.offset = 0
        self.data_size = 0
        self.cmd = 0

    def readFrame(self):

        # Read exactly one byte
        data = readSock(self.sock, 1)
        c = data[0]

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

                self.protocol.inputBuffer[self.offset] = c
                self.offset += 1

            else:

                if (self.checksum & 0xFF) == c:

                    if not self.err_rcvd:

                        self.protocol.bufferIndex = 0
                        self.protocol.evaluateCommand(self.cmd, self.data_size)

                self.reset_parser()