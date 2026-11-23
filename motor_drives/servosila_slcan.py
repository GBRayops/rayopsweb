###################################################################################################
#
#  This module comes with Servosila SC-25C Brushless Motor Controllers.
#
#  Shared Python translation of servosila-common/slcan-decoder.h, slcan-encoder.h and
#  canopen-decoder.h, reused by the Python sample scripts (slcan-telemetry, slcan-discover-devices,
#  slcan-servo-set-position, slcan-read-work-zone-count, slcan-reset, ...).
#
#  The code is provided "AS IS" without any kind of guarantees or warranties.
#  Use it at your own risk.
#
#  The code is free for everyone to use, modify or redistribute.
#
#  www.servosila.com
#
###################################################################################################


#--------------------------------------------------------------------------------------------------
# CANopen helpers (translated from servosila-common/canopen-decoder.h)
#--------------------------------------------------------------------------------------------------

def extract_node_id_from_can_id(can_id: int) -> int:
    return can_id & 127            # 0000-1111111

def extract_cob_id_from_can_id(can_id: int) -> int:
    return can_id & 0x780          # 1111-0000000

MAX_FLOAT16 = 128.0

def decode_float16(bits: int) -> float:
    # ATTENTION: FLOAT16 is transmitted as INT16
    return float(bits) * (MAX_FLOAT16 / 32767.0)


#--------------------------------------------------------------------------------------------------
# SLCAN encoder (translated from servosila-common/slcan-encoder.h)
#--------------------------------------------------------------------------------------------------

def _int2hex(n: int) -> str:
    return "0123456789ABCDEF"[n & 0xF]

def slcan_encode_11bit(can_id: int, payload: bytes) -> str:
    """Encodes an SLCAN text message (11bit CAN ID) ready to be written to the serial port.
    payload can be shorter than 8 bytes; a full 8-byte payload is always sent, as in the C++ samples."""
    payload = bytes(payload) + bytes(8 - len(payload))    # zero-pad to 8 bytes, like the C++ samples do
    chars = ['t']
    chars.append(_int2hex((can_id >> 8) & 0xF))
    chars.append(_int2hex((can_id >> 4) & 0xF))
    chars.append(_int2hex( can_id       & 0xF))
    chars.append(_int2hex(len(payload)))
    for byte in payload:
        chars.append(_int2hex((byte >> 4) & 0xF))
        chars.append(_int2hex( byte       & 0xF))
    chars.append('\r')
    return "".join(chars)


#--------------------------------------------------------------------------------------------------
# SLCAN decoder (translated from servosila-common/slcan-decoder.h)
#
# SLCAN commands:  T iiiiiiii L dddddddddddddddd[CR]
#--------------------------------------------------------------------------------------------------

class SlcanDecoder:
    def __init__(self):
        self._buffer = bytearray()
        self._state = False    # waiting for [CR]
        self.can_id = 0
        self.payload = b""

    def reset(self):
        self._buffer = bytearray()
        self._state = False

    def process_symbol(self, symbol: int) -> bool:
        """Feed a single byte to the decoder.
        Returns True if a complete SLCAN message has just been received."""
        result = False

        if symbol in (ord('t'), ord('T')):     # 11bit or 29bit identifier
            self._buffer = bytearray([symbol])
            self._state = True
        elif (ord('0') <= symbol <= ord('9')) or (ord('A') <= symbol <= ord('F')):
            if self._state:
                self._buffer.append(symbol)
            else:
                self.reset()                   # a stray known symbol
        elif symbol in (13, 10):               # [CR] or [LF]
            if self._state:
                result = self._parse()
                self.reset()                   # CR is not added to the buffer
            else:
                self.reset()                   # a random [CR]
        else:
            self.reset()                       # unknown symbol

        return result

    def _parse(self) -> bool:
        if self._buffer[0] == ord('t'):
            return self._parse_11bit()
        elif self._buffer[0] == ord('T'):
            return self._parse_29bit()
        return False

    def _parse_11bit(self) -> bool:
        buf = self._buffer
        nsymbols = len(buf)

        if nsymbols < 5:            # minimal message is t 001 0 [CR]
            return False

        can_id  = self._hex2int(buf[3])
        can_id |= self._hex2int(buf[2]) << 4
        can_id |= self._hex2int(buf[1]) << 8

        length = self._hex2int(buf[4])

        if length > 8 or (1 + 3 + 1 + 2 * length) != nsymbols:
            return False

        self.can_id = can_id
        self.payload = self._decode_payload(buf, 5, length)
        return True

    def _parse_29bit(self) -> bool:
        buf = self._buffer
        nsymbols = len(buf)

        if nsymbols < 10:            # minimal message is T 12345678 0 [CR]
            return False

        can_id = 0
        for i in range(1, 9):
            can_id |= self._hex2int(buf[i]) << (4 * (8 - i))

        length = self._hex2int(buf[9])

        if length > 8 or (1 + 8 + 1 + 2 * length) != nsymbols:
            return False

        self.can_id = can_id
        self.payload = self._decode_payload(buf, 10, length)
        return True

    @staticmethod
    def _decode_payload(buf: bytearray, offset: int, length: int) -> bytes:
        payload = bytearray(8)
        for i in range(length):
            hi = SlcanDecoder._hex2int(buf[offset + 2 * i])
            lo = SlcanDecoder._hex2int(buf[offset + 2 * i + 1])
            payload[i] = (hi << 4) | lo
        return bytes(payload)

    @staticmethod
    def _hex2int(symbol: int) -> int:
        if ord('0') <= symbol <= ord('9'):
            return symbol - ord('0')
        elif ord('A') <= symbol <= ord('F'):
            return symbol - ord('A') + 10
        return 0    # ERROR: should never happen
