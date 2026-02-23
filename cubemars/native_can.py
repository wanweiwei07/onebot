import struct

import can


class NativeCAN:
    """CubeMars servo CAN packet builder (extended CAN frame)."""

    CAN_ID_BITS = {
        'Control_mode': slice(8, 16),
        'Source_node_ID': slice(0, 8),
    }

    CONTROL_MODES = {
        'Duty_cycle_mode': 0,
        'Current_loop_mode': 1,
        'Current_brake_mode': 2,
        'Velocity_mode': 3,
        'Position_mode': 4,
        'Set_origin_mode': 5,
        'Position_velocity_loop_mode': 6,
    }

    def __init__(self, node_id):
        self.node_id = int(node_id)

    def _build_arbitration_id(self, control_mode):
        shift = self.CAN_ID_BITS['Control_mode'].start
        return self.node_id | (self.CONTROL_MODES[control_mode] << shift)

    @staticmethod
    def _append_s32(buffer, value):
        buffer.extend(struct.pack('>i', int(value)))

    @staticmethod
    def _append_s16(buffer, value):
        buffer.extend(struct.pack('>h', int(value)))

    def set_duty(self, duty):
        payload = bytearray()
        self._append_s32(payload, duty * 100000.0)
        return can.Message(arbitration_id=self._build_arbitration_id('Duty_cycle_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_current(self, current_a):
        payload = bytearray()
        self._append_s32(payload, current_a * 1000.0)
        return can.Message(arbitration_id=self._build_arbitration_id('Current_loop_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_cb(self, current_a):
        payload = bytearray()
        self._append_s32(payload, current_a * 1000.0)
        return can.Message(arbitration_id=self._build_arbitration_id('Current_brake_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_rpm(self, rpm_erpm):
        payload = bytearray()
        self._append_s32(payload, rpm_erpm)
        return can.Message(arbitration_id=self._build_arbitration_id('Velocity_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_pos(self, pos_deg):
        payload = bytearray()
        self._append_s32(payload, pos_deg * 10000.0)  # manual: int32(pos*10000)
        return can.Message(arbitration_id=self._build_arbitration_id('Position_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_origin(self, set_origin_mode):
        payload = bytearray([int(set_origin_mode) & 0xFF])  # manual: 1-byte mode
        return can.Message(arbitration_id=self._build_arbitration_id('Set_origin_mode'),
                           data=payload,
                           is_extended_id=True)

    def set_pos_spd(self, pos_deg, spd_erpm, acc_erpm_s2):
        payload = bytearray()
        self._append_s32(payload, pos_deg * 10000.0)
        self._append_s16(payload, spd_erpm / 10.0)
        self._append_s16(payload, acc_erpm_s2 / 10.0)
        return can.Message(arbitration_id=self._build_arbitration_id('Position_velocity_loop_mode'),
                           data=payload,
                           is_extended_id=True)

    def parse_feedback_8b(self, rx_message):
        """
        Parse 8-byte feedback payload:
        [pos_hi,pos_lo,spd_hi,spd_lo,cur_hi,cur_lo,temp,error]
        """
        if len(rx_message.data) < 8:
            raise ValueError(f'feedback length must be >=8, got {len(rx_message.data)}')
        data = rx_message.data
        pos_int = struct.unpack('>h', bytes(data[0:2]))[0]
        spd_int = struct.unpack('>h', bytes(data[2:4]))[0]
        cur_int = struct.unpack('>h', bytes(data[4:6]))[0]
        control_mode = (rx_message.arbitration_id >> self.CAN_ID_BITS['Control_mode'].start) & 0xFF
        return {
            'control_mode': int(control_mode),
            'motor_pos_deg': float(pos_int * 0.1),
            'motor_spd_erpm': float(spd_int * 10.0),
            'motor_cur_a': float(cur_int * 0.01),
            'motor_temp_c': int(data[6]),
            'motor_error': int(data[7]),
        }
