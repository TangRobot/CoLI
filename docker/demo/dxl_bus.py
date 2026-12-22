"""Emulated Dynamixel Protocol 2.0 bus with X-series servos on a pseudo-terminal.

Written from the public protocol description, independently of dynamixel_sdk.
It implements WRITE, READ, SYNC READ and SYNC WRITE, the control-table
entries CoLI uses, the time each packet needs on the wire at the bus baud rate
and the servos' default 0.5 ms return delay. The servo motion model (first-order
response with a speed limit) is an assumption, not an identified model.
"""
import os
import pty
import select
import struct
import termios
import threading
import time
import tty

OPERATING_MODE, TORQUE_ENABLE, GOAL_PWM = 11, 64, 100
PROFILE_VELOCITY, GOAL_POSITION, PRESENT_POSITION = 112, 116, 132
MODE_EXTENDED_POSITION, MODE_PWM = 4, 16
HEADER = b"\xff\xff\xfd\x00"
RETURN_DELAY = 0.0005
TICKS_PER_REV = 4096
RESPONSE_TIME = 0.03
PRETENSION_TIME = 0.2


def crc16(data):
    """CRC-16 with polynomial 0x8005, as used by Protocol 2.0."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def signed32(value):
    """Interpret the low 32 bits as a signed integer."""
    value &= 0xFFFFFFFF
    return value - 2**32 if value >= 2**31 else value


def status_packet(servo_id, params):
    """Build a status packet without error; stuffing is applied if needed."""
    payload = (b"\x55\x00" + params).replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
    body = HEADER + bytes([servo_id]) + struct.pack("<H", len(payload) + 2) + payload
    return body + struct.pack("<H", crc16(body))


class Servo:
    """Registers and a simple motion model for one servo."""

    def __init__(self, start, slack, max_rpm):
        self.table = bytearray(256)
        self.position = float(start)
        self.tight = start + slack
        self.max_speed = max_rpm / 60 * TICKS_PER_REV
        self.hand = 0.0

    def get(self, address, size):
        """Read a little-endian register."""
        return int.from_bytes(self.table[address:address + size], "little")

    def step(self, dt):
        """Advance the motion model by dt seconds."""
        if self.table[TORQUE_ENABLE]:
            if self.table[OPERATING_MODE] == MODE_PWM:
                # Constant PWM winds the tendon up until it is tight; from then
                # on the shaft follows the tendon, which the hand moves.
                gain = min(1.0, dt / PRETENSION_TIME)
                self.position += (self.tight - self.position) * gain
                if abs(self.tight - self.position) < 0.5:
                    self.position = self.tight
                self.position_out = self.position + self.hand
            else:
                goal = signed32(self.get(GOAL_POSITION, 4))
                limit = self.max_speed
                profile = self.get(PROFILE_VELOCITY, 4)
                if profile:
                    limit = min(limit, profile * 0.229 / 60 * TICKS_PER_REV)
                move = (goal - self.position) * min(1.0, dt / RESPONSE_TIME)
                self.position += max(-limit * dt, min(limit * dt, move))
                self.position_out = self.position
        else:
            self.position_out = self.position
        value = int(round(self.position_out)) & 0xFFFFFFFF
        self.table[PRESENT_POSITION:PRESENT_POSITION + 4] = struct.pack("<I", value)


class Bus(threading.Thread):
    """Serve one chain of servos on a pseudo-terminal."""

    def __init__(self, name, baud, starts, slacks, max_rpm, hand=None):
        super().__init__(daemon=True, name=name)
        self.baud = baud
        self.hand = hand
        self.hand_start = None
        self.servos = {i + 1: Servo(s, k, max_rpm)
                       for i, (s, k) in enumerate(zip(starts, slacks))}
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.sync_reads = []
        self.sync_writes = []
        self.single_reads = []
        self.pwm_writes = []
        self.bad_packets = 0
        self.speed_code = None
        self.running = True

    def present(self):
        """Signed present positions of all servos."""
        return [signed32(s.get(PRESENT_POSITION, 4)) for s in self.servos.values()]

    def torque(self):
        """Torque-enable flags of all servos."""
        return [s.table[TORQUE_ENABLE] for s in self.servos.values()]

    def advance(self):
        """Advance all servos to the current time."""
        now = time.perf_counter()
        dt, self.clock = now - self.clock, now
        if self.hand and self.hand_start is not None:
            for servo, offset in zip(self.servos.values(), self.hand(now - self.hand_start)):
                servo.hand = offset
        while dt > 0:
            step = min(dt, 0.002)
            for servo in self.servos.values():
                servo.step(step)
            dt -= step

    def wire(self, size):
        """Wait for the time `size` bytes occupy the bus."""
        time.sleep(size * 10 / self.baud)

    def handle(self, servo_id, instruction, params, size):
        """Execute one instruction packet and reply if the protocol asks for it."""
        self.wire(size)
        self.advance()
        if self.speed_code is None:
            self.speed_code = termios.tcgetattr(self.slave)[5]
        if instruction == 0x03 and servo_id in self.servos:
            address = struct.unpack_from("<H", params)[0]
            servo = self.servos[servo_id]
            # The operating mode is in EEPROM: it is locked while torque is on.
            if address != OPERATING_MODE or not servo.table[TORQUE_ENABLE]:
                servo.table[address:address + len(params) - 2] = params[2:]
            if address == TORQUE_ENABLE and params[2]:
                servo.table[GOAL_POSITION:GOAL_POSITION + 4] = \
                    servo.table[PRESENT_POSITION:PRESENT_POSITION + 4]
            if address == GOAL_PWM:
                self.pwm_writes.append(struct.unpack("<h", params[2:4])[0])
            self.reply(status_packet(servo_id, b""), 1)
        elif instruction == 0x02 and servo_id in self.servos:
            address, count = struct.unpack("<HH", params)
            data = bytes(self.servos[servo_id].table[address:address + count])
            if address == PRESENT_POSITION:
                self.single_reads.append((servo_id, signed32(int.from_bytes(data, "little"))))
            self.reply(status_packet(servo_id, data), 1)
        elif instruction == 0x82:
            address, count = struct.unpack_from("<HH", params)
            answer = b"".join(
                status_packet(i, bytes(self.servos[i].table[address:address + count]))
                for i in params[4:])
            self.sync_reads.append((time.perf_counter(), self.present()))
            self.reply(answer, len(params) - 4)
        elif instruction == 0x83:
            address, count = struct.unpack_from("<HH", params)
            goals = []
            for k in range(4, len(params), count + 1):
                data = params[k + 1:k + 1 + count]
                self.servos[params[k]].table[address:address + count] = data
                goals.append(signed32(int.from_bytes(data, "little")))
            self.sync_writes.append((time.perf_counter(), goals))
        else:
            self.bad_packets += 1

    def reply(self, data, packets):
        """Send status packets after the return delays and their wire time."""
        time.sleep(packets * RETURN_DELAY)
        self.wire(len(data))
        os.write(self.master, data)

    def run(self):
        self.clock = time.perf_counter()
        buffer = b""
        while self.running:
            if select.select([self.master], [], [], 0.005)[0]:
                buffer += os.read(self.master, 4096)
            self.advance()
            while True:
                start = buffer.find(HEADER)
                if start < 0 or len(buffer) < start + 7:
                    break
                buffer = buffer[start:]
                size = 7 + struct.unpack_from("<H", buffer, 5)[0]
                if len(buffer) < size:
                    break
                packet, buffer = buffer[:size], buffer[size:]
                if crc16(packet[:-2]) != struct.unpack("<H", packet[-2:])[0]:
                    self.bad_packets += 1
                    continue
                payload = packet[8:-2].replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")
                self.handle(packet[4], packet[7], payload, size)

    def stop(self):
        """Stop the thread and close the pseudo-terminal."""
        self.running = False
        self.join()
        os.close(self.master)
        os.close(self.slave)
