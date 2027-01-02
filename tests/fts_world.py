"""Lo que rodea al FTS simulado: el GNSS y la batería que mide, su emisora de tierra y los motores que corta.

fts_sim (drone-ros, paquete drone_fts) es el FTS: un proceso sin ROS 2 ni PX4. Esta clase hace de mundo físico:

- GNSS del FTS: la posición verdadera del simulador SIH más ruido. No pasa por la estimación de PX4.
- Emisora I-09: tramas CRSF a 50 Hz con el interruptor de armado (A) y el pulsador de terminación (B).
- Motores: con la orden de corte I-07 pone a cero el empuje y el par máximos de SIH. PX4 sigue creyendo que manda sobre
  ellos, igual que si se quedaran sin alimentación.
- GNSS de PX4: puede sustituirlo por uno que deriva despacio, coherente en posición y velocidad (SIM-11).

Usa el enlace MAVLink que PX4 SITL reserva para el visor de SIH (19410), para no mezclarse con tierra ni con el companion.
"""

import os
import random
import socket
import subprocess
import threading
import time

os.environ.setdefault('MAVLINK20', '1')

from pymavlink import mavutil  # noqa: E402

M_PER_DEG_LAT = 111194.9
WORLD_PORT, RC_PORT, CUT_PORT = 14061, 14062, 14063
LOW, HIGH = 172, 1811
RC_PERIOD_S, GNSS_PERIOD_S = 0.02, 0.1
NOISE_M = 0.5


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else crc << 1
    return crc


def crsf_frame(kind, payload):
    body = bytes([kind]) + bytes(payload)
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8(body)])


def crsf_channels(a, b):
    packed = 0
    for i, value in enumerate([a, b] + [992] * 14):
        packed |= value << (11 * i)
    return crsf_frame(0x16, packed.to_bytes(22, 'little'))


class FtsWorld(threading.Thread):
    def __init__(self, fts_sim, volume, pty, log_path):
        super().__init__(daemon=True)
        self.cmd = [fts_sim, volume, str(WORLD_PORT), str(RC_PORT), str(CUT_PORT), pty]
        self.log_path = log_path
        self.proc = None
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cut_in = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cut_in.bind(('127.0.0.1', CUT_PORT))
        self.cut_in.setblocking(False)
        self.mav = mavutil.mavlink_connection('udpin:127.0.0.1:19410', source_system=1, source_component=51)
        self.rng = random.Random(1)
        self.truth = None             # HIL_STATE_QUATERNION
        self.radio = True
        self.a, self.b = LOW, LOW
        self.gnss = lambda fix: fix   # lo cambian las pruebas: recibe y devuelve [tipo, sats, lat_e7, lon_e7, alt_mm, hacc_mm]
        self.battery_mv = 8000
        self.cut_t = None             # llegada de la primera orden de corte
        self.sent = {'rc': None, 'gnss': None}         # último envío de cada entrada del FTS
        self.cut_sent = None          # los mismos instantes cuando llegó el corte
        self.cut_truth = None
        self.max_step_s = 0.0         # mayor hueco de este bucle: si crece, las medidas de tiempo no valen
        self._drift = None

    # ------------------------------------------------------------ FTS
    def power_on(self, volume=None):
        if volume:
            self.cmd[1] = volume
        self.proc = subprocess.Popen(self.cmd, stdout=open(self.log_path, 'a'), stderr=subprocess.STDOUT)

    def power_off(self):
        """Se queda sin alimentación: muere sin avisar."""
        self.proc.kill()
        self.proc.wait()

    def test_and_arm(self):
        """Secuencia del piloto en prevuelo: prueba con B, soltar, y armar con A (SR-FTS-003, SR-FTS-007)."""
        time.sleep(1.5)
        self.b = HIGH
        time.sleep(0.8)
        self.b = LOW
        time.sleep(0.3)
        self.a = HIGH
        time.sleep(0.8)

    def send_rc(self, data):
        self.out.sendto(data, ('127.0.0.1', RC_PORT))

    # ------------------------------------------------------------ PX4
    def start_px4_gnss_drift(self, px4_bin, north_mps, accel=0.2):
        """Sustituye el GNSS de PX4 por otro que se equivoca cada vez más hacia el sur: el dron real se va al norte."""
        self._drift = {'v': 0.0, 'd': 0.0, 'target': north_mps, 'accel': accel, 't': time.time()}
        subprocess.run([os.path.join(px4_bin, 'px4-sensor_gps_sim'), 'stop'], stdout=subprocess.DEVNULL, timeout=5)

    def _send_px4_gnss(self):
        d, t, now = self._drift, self.truth, time.time()
        dt, d['t'] = now - d['t'], now
        d['v'] = min(d['target'], d['v'] + d['accel'] * dt)
        d['d'] += d['v'] * dt
        self.mav.mav.hil_gps_send(0, 3, t.lat - round(d['d'] / M_PER_DEG_LAT * 1e7), t.lon, t.alt, 90, 178, 0,
                                  t.vx - round(d['v'] * 100), t.vy, t.vz, 65535, 12)

    def _cut_motors(self):
        for name in (b'SIH_T_MAX', b'SIH_Q_MAX'):
            self.mav.mav.param_set_send(1, 1, name, 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    # ------------------------------------------------------------ bucle
    def run(self):
        next_rc = next_gnss = next_bat = next_cut = last = time.time()
        while True:
            now = time.time()
            self.max_step_s = max(self.max_step_s, now - last)
            last = now
            while (m := self.mav.recv_match(type='HIL_STATE_QUATERNION', blocking=False)) is not None:
                self.truth = m
                if self._drift:
                    self._send_px4_gnss()
            try:
                while True:
                    if self.cut_in.recv(64) == b'CUT 1' and self.cut_t is None:
                        self.cut_t, self.cut_sent, self.cut_truth = time.time(), dict(self.sent), self.truth
            except BlockingIOError:
                pass
            if self.cut_t is not None and now >= next_cut:
                next_cut = now + 0.2          # repetido por si se pierde un mensaje
                self._cut_motors()
            if now >= next_rc:
                next_rc = max(next_rc + RC_PERIOD_S, now)
                if self.radio:
                    self.send_rc(crsf_channels(self.a, self.b) + crsf_frame(0x14, [70, 70, 100, 8, 0, 4, 3, 70, 100, 8]))
                    self.sent['rc'] = time.time()
            if now >= next_gnss and self.truth is not None:
                next_gnss = max(next_gnss + GNSS_PERIOD_S, now)
                noise = [round(self.rng.gauss(0, NOISE_M) / M_PER_DEG_LAT * 1e7) for _ in range(2)]
                fix = self.gnss([3, 14, self.truth.lat + noise[0], self.truth.lon + noise[1], self.truth.alt, 1200])
                if fix:
                    self.out.sendto(('GNSS %d %d %d %d %d %d' % tuple(fix)).encode(), ('127.0.0.1', WORLD_PORT))
                    self.sent['gnss'] = time.time()
            if now >= next_bat:
                next_bat = now + 0.5
                self.out.sendto(b'BAT %d' % self.battery_mv, ('127.0.0.1', WORLD_PORT))
            time.sleep(0.002)

    def reaction_ms(self, source):
        """De la entrada ('rc' o 'gnss') que completa la condición de disparo a la orden de corte (SR-FTS-001)."""
        return (self.cut_t - self.cut_sent[source]) * 1e3
