import struct
import time

try:
    import serial
except ImportError:
    serial = None


class RLinkSerial:
    """R-Link serial protocol helper with optional serial session support."""

    COMM_PACKET_ID = {
        'COMM_GET_VALUES': 4,
        'COMM_SET_DUTY': 5,
        'COMM_SET_CURRENT': 6,
        'COMM_SET_CURRENT_BRAKE': 7,
        'COMM_SET_RPM': 8,
        'COMM_SET_POS': 9,
        'COMM_ROTOR_POSITION': 22,
        'COMM_GET_VALUES_SETUP': 50,
        'COMM_SET_POS_SPD': 91,
        'COMM_SET_POS_ORIGIN': 95,
    }

    def __init__(self, port='COM3', baudrate=921600, timeout=0.02):
        self.port = port
        self.baudrate = int(baudrate)
        self.timeout = float(timeout)
        self._ser = None

    @staticmethod
    def crc16(data):
        cksum = 0
        for b in data:
            c = ((cksum >> 8) ^ int(b)) & 0xFF
            cksum = ((cksum << 8) & 0xFFFF) ^ RLinkSerial._crc16_byte(c)
        return cksum

    @staticmethod
    def _crc16_byte(c):
        c <<= 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else ((c << 1) & 0xFFFF)
        return c

    @classmethod
    def build_packet(cls, cmd_id, payload=b''):
        body = bytes([int(cmd_id) & 0xFF]) + bytes(payload)
        if len(body) > 255:
            raise ValueError(f'packet too long: {len(body)}')
        crc = cls.crc16(body)
        return bytes([0x02, len(body)]) + body + bytes([(crc >> 8) & 0xFF, crc & 0xFF, 0x03])

    @classmethod
    def comm_get_values(cls):
        return cls.build_packet(cls.COMM_PACKET_ID['COMM_GET_VALUES'])

    @classmethod
    def comm_get_values_setup_all(cls):
        return cls.build_packet(cls.COMM_PACKET_ID['COMM_GET_VALUES_SETUP'], payload=b'\xFF\xFF\xFF\xFF')

    @classmethod
    def comm_get_rotor_position_stream(cls):
        # manual example: 02 02 0B 04 9C 7E 03
        return cls.build_packet(0x0B, payload=b'\x04')

    @classmethod
    def comm_set_pos(cls, pos_deg):
        # R-Link serial protocol uses int32(pos * 1e6) for COMM_SET_POS.
        payload = struct.pack('>i', int(pos_deg * 1000000.0))
        return cls.build_packet(cls.COMM_PACKET_ID['COMM_SET_POS'], payload=payload)

    @classmethod
    def comm_set_pos_spd(cls, pos_deg, spd_erpm, acc_erpm_s2):
        # R-Link serial variant: int32(pos*1e6), int32(spd), int32(acc).
        payload = struct.pack('>iii',
                              int(pos_deg * 1000000.0),
                              int(spd_erpm),
                              int(acc_erpm_s2))
        return cls.build_packet(cls.COMM_PACKET_ID['COMM_SET_POS_SPD'], payload=payload)

    @classmethod
    def comm_set_pos_origin(cls, mode):
        payload = bytes([int(mode) & 0xFF])
        return cls.build_packet(cls.COMM_PACKET_ID['COMM_SET_POS_ORIGIN'], payload=payload)

    @staticmethod
    def comm_power_on_raw():
        # Widely used R-Link startup sequence from vendor examples.
        return bytes([0x40, 0x80, 0x20, 0x02, 0x21, 0xC0])

    @classmethod
    def parse_packet(cls, frame):
        """
        Parse one full frame in format:
        0x02 + length + body + crc_hi + crc_lo + 0x03
        Returns body bytes (cmd + payload) on success, otherwise None.
        """
        if len(frame) < 6:
            return None
        if frame[0] != 0x02 or frame[-1] != 0x03:
            return None
        length = int(frame[1])
        if len(frame) != length + 5:
            return None
        body = bytes(frame[2:2 + length])
        crc_rx = (int(frame[2 + length]) << 8) | int(frame[3 + length])
        if cls.crc16(body) != crc_rx:
            return None
        return body

    def open(self):
        if serial is None:
            raise ImportError('pyserial is required for RLinkSerial session methods')
        self._ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout)
        self._ser.reset_input_buffer()
        self._ser.reset_output_buffer()
        return self

    def close(self):
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    @property
    def is_open(self):
        return self._ser is not None

    def send(self, frame):
        if self._ser is None:
            raise RuntimeError('RLinkSerial is not open')
        self._ser.write(frame)
        self._ser.flush()

    def read_available(self):
        if self._ser is None:
            raise RuntimeError('RLinkSerial is not open')
        n = self._ser.in_waiting
        if n <= 0:
            return b''
        return bytes(self._ser.read(n))

    def transact(self, frame, probe_time_s=0.2):
        self.send(frame)
        end_t = time.time() + float(probe_time_s)
        rx = bytearray()
        while time.time() < end_t:
            chunk = self.read_available()
            if chunk:
                rx.extend(chunk)
            time.sleep(0.01)
        return bytes(rx)

    def startup(self, probe_time_s=0.2):
        return self.transact(RLinkSerial.comm_power_on_raw(), probe_time_s=probe_time_s)

    def set_pos(self, pos_deg, probe_time_s=0.2):
        frame = RLinkSerial.comm_set_pos(pos_deg)
        return self.transact(frame, probe_time_s=probe_time_s)

    def set_pos_spd(self, pos_deg, spd_erpm, acc_erpm_s2, probe_time_s=0.2):
        frame = RLinkSerial.comm_set_pos_spd(pos_deg, spd_erpm=spd_erpm, acc_erpm_s2=acc_erpm_s2)
        return self.transact(frame, probe_time_s=probe_time_s)
