#!/usr/bin/env python3
"""Contingencias de PX4 con el plan de operación cargado (hito S4, DOC-10 §5). Una simulación limpia por caso.

  python3 sitl_fcu_contingency_test.py CASO PLAN.json

  load      SR-MSN-003: carga y relectura; detecta cambios hechos por otra estación y vuelve a cargar
  velocidad SR-FMS-011-D: PX4 no pasa del límite aunque se le ordene más, ni con una misión ni a mano
  sim08     SIM-08: pérdida del C2 en crucero -> regreso
  sim09     SIM-09: C2 con latencia y pérdidas -> telemetría >= 1 Hz y sin regreso intempestivo
  sim10     SIM-10: pérdida de GNSS -> contingencia de PX4
  sim12     SIM-12: geovalla: rechaza un destino fuera y regresa si el piloto la cruza
  sim16b    SIM-16 (b): caída de todo el companion, con el C2 -> regreso
  sim17     SIM-17: batería crítica -> regreso
  sim18     SIM-18: fallo de un motor; informativo, solo registra el resultado

PLAN.json sale de `ros2 run drone_core drone_fcu_plan OPS_DIR MISSIONS_DIR MISION`. El caso carga el plan con el mismo
código que el nodo fcu_loader (drone_fcu_loader, en PYTHONPATH) y vuela con DO_REPOSITION, como mission_manager. No usa
ROS 2: lo que se prueba es PX4 con esos límites. Enlaces de PX4 SITL: 14550 tierra, 14540 companion, 14030 carga.
"""

import collections
import json
import math
import os
import random
import sys
import time

os.environ.setdefault('MAVLINK20', '1')

from drone_fcu_loader import loader as L  # noqa: E402
from drone_fcu_loader.fcu_link import FENCE, FcuLink  # noqa: E402
from drone_fcu_loader.plan import FcuPlan  # noqa: E402
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
MODES = {(3, 0): 'POSICION', (4, 2): 'DESPEGUE', (4, 3): 'HOLD', (4, 4): 'MISION', (4, 5): 'REGRESO', (4, 6): 'ATERRIZAJE',
         (10, 0): 'TERMINACION', (2, 0): 'ALTITUD', (5, 0): 'ACRO', (7, 0): 'ESTABILIZADO', (4, 9): 'DESCENSO'}
CRUISE_M = 40.0
DL_LOSS_S = 10.0       # COM_DL_LOSS_T (TBD-2, valor por defecto de PX4)
FAIL_ACT_S = 5.0       # COM_FAIL_ACT_T: espera en Hold antes de actuar
HEARTBEAT_S = 2.5      # PX4 da por vivo un enlace este tiempo tras el último latido (TIMEOUT en mavlink_receiver.cpp)
MARGIN_S = 2.0         # avisos de modo a 1 Hz y planificación
GNSS_LIMIT_S = 10.0    # TBD-3 está sin fijar: es el límite de esta prueba, no un requisito
results = []


def log(text):
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


def check(name, ok, detail=''):
    results.append((name, bool(ok), detail))
    log(f'{name}: {"PASA" if ok else "FALLA"} {detail}')


def finish(case):
    print(f'\nRESUMEN {case}')
    for name, ok, detail in results:
        print(f'  {"PASA " if ok else "FALLA"}  {name:58s} {detail}')
    passed = sum(ok for _, ok, _ in results)
    print(f'{passed}/{len(results)} pasan')
    return 0 if results and passed == len(results) else 1


class DegradedLink:
    """Mensajes de tierra con latencia, variación y pérdidas, en los dos sentidos."""

    def __init__(self, delay_s=0.0, jitter_s=0.0, loss=0.0, seed=1):
        self.delay_s, self.jitter_s, self.loss = delay_s, jitter_s, loss
        self.rng = random.Random(seed)
        self.queue = collections.deque()

    def put(self, item):
        if self.rng.random() >= self.loss:
            self.queue.append((time.time() + self.delay_s + self.rng.uniform(0, self.jitter_s), item))

    def ready(self):
        now = time.time()
        out = [i for t, i in self.queue if t <= now]
        self.queue = collections.deque((t, i) for t, i in self.queue if t > now)
        return out


class Vehicle:
    def __init__(self, plan):
        self.plan = plan
        self.hub = plan.mission[0][1:3]
        self.gcs = mavutil.mavlink_connection('udpin:127.0.0.1:14550', source_system=255, source_component=190)
        self.obc = mavutil.mavlink_connection('udpin:127.0.0.1:14540', source_system=1, source_component=191)
        self.link = FcuLink('udpin:127.0.0.1:14030')
        self.gcs_on = self.obc_on = True
        self.down, self.up = DegradedLink(), DegradedLink()
        self.stick = None             # (cabeceo, alabeo, gas) del mando del piloto, 0-1000 el gas
        self.mode, self.armed, self.pos, self.pos_times = None, False, None, []
        self.home_alt = None
        self.speed = 0.0              # horizontal, respecto al suelo
        self.texts, self.acks, self.history = [], [], []
        self._beat = self._stick_t = 0.0

    # ---------------------------------------------------------------- bucle
    def spin(self, duration, until=None):
        """Atiende los enlaces. Devuelve True en cuanto se cumple until."""
        end = time.time() + duration
        while True:
            now = time.time()
            if now - self._beat >= 1.0:
                self._beat = now
                if self.gcs_on:
                    self.up.put(None)
                if self.obc_on:
                    self.obc.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 4)
            for _ in self.up.ready():
                self.gcs.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 4)
            if self.stick and now - self._stick_t >= 0.05:
                self._stick_t = now
                x, y, z = self.stick
                self.gcs.mav.manual_control_send(1, x, y, z, 0, 0)
            while self.obc.recv_match(blocking=False) is not None:
                pass
            while True:
                m = self.gcs.recv_match(blocking=False)
                if m is None:
                    break
                if m.get_srcComponent() == 1:
                    self.down.put(m)
            for m in self.down.ready():
                self.on_message(m)
            if until is not None and until():
                return True
            if time.time() >= end:
                return False
            time.sleep(0.005)

    def on_message(self, m):
        kind = m.get_type()
        if kind == 'HEARTBEAT':
            mode = MODES.get(((m.custom_mode >> 16) & 255, (m.custom_mode >> 24) & 255), hex(m.custom_mode))
            self.armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if mode != self.mode:
                self.mode = mode
                self.history.append((time.time(), mode))
                log(f'  modo: {mode}')
        elif kind == 'GLOBAL_POSITION_INT':
            self.pos = (m.lat * 1e-7, m.lon * 1e-7, m.alt * 1e-3)
            self.pos_times.append(time.time())
            self.speed = math.hypot(m.vx, m.vy) * 1e-2
        elif kind == 'STATUSTEXT':
            self.texts.append(m.text)
            log(f'  PX4: {m.text.strip()}')
        elif kind == 'COMMAND_ACK':
            self.acks.append((m.command, m.result))

    # ---------------------------------------------------------------- órdenes
    def command(self, cmd, *params):
        self.acks.clear()
        p = list(params) + [0] * (7 - len(params))
        self.gcs.mav.command_long_send(1, 1, cmd, 0, *p)

    def goto(self, lat, lon, alt_rel, speed=-1):
        self.acks.clear()
        self.obc.mav.command_int_send(1, 1, M.MAV_FRAME_GLOBAL, M.MAV_CMD_DO_REPOSITION, 0, 0, speed, 1, 0, math.nan,
                                      round(lat * 1e7), round(lon * 1e7), self.home_alt + alt_rel)

    def height(self):
        return self.pos[2] - self.home_alt

    def local(self, lat=None, lon=None):
        """(norte, este) en metros desde el hub."""
        lat, lon = (self.pos[0], self.pos[1]) if lat is None else (lat, lon)
        return ((lat - self.hub[0]) * 111194.9,
                (lon - self.hub[1]) * 111194.9 * math.cos(math.radians(self.hub[0])))

    def distance_to_hub(self):
        return math.hypot(*self.local())

    def plan_param(self, name):
        return self.plan.params[name]

    def set_param(self, name, value):
        """Ajustes de la simulación. Por el enlace de carga, que es síncrono."""
        got = self.link.set_param(name, value)
        if abs(got - value) > 1e-3:
            raise RuntimeError(f'{name}: PX4 devuelve {got}')

    # ---------------------------------------------------------------- pasos comunes
    def load(self):
        loader = L.Loader(self.link)
        loader.set_plan(self.plan)
        end = time.time() + 30
        while time.time() < end:
            self.link.poll(0.3)
            self.spin(0.0)
            if self.link.connected() and loader.load().state == L.VERIFIED:
                break
        check('plan cargado y verificado por relectura', loader.status.state == L.VERIFIED, loader.status.message)
        return loader

    def fly_cruise(self):
        """Arma, despega a la altura de crucero y sale hacia la zona de suelta."""
        end = time.time() + 40
        while not self.armed and time.time() < end:
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.spin(2.0, lambda: self.armed)
        check('armado con el plan cargado', self.armed)
        if not self.armed or self.pos is None:
            return False
        self.home_alt = self.pos[2]
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, self.home_alt + CRUISE_M)
        if not self.spin(60, lambda: self.height() > CRUISE_M - 1.5):
            check('despegue a la altura de crucero', False, f'{self.height():.1f} m')
            return False
        _, lat, lon, _ = self.plan.mission[-2]
        self.goto(lat, lon, CRUISE_M)
        ok = self.spin(30, lambda: self.mode == 'HOLD' and self.distance_to_hub() > 25)
        check('en crucero hacia la zona de suelta', ok, f'a {self.distance_to_hub():.0f} m del hub')
        return ok

    def wait_mode(self, names, timeout):
        """Segundos hasta entrar en uno de los modos, o None."""
        t0 = time.time()
        return time.time() - t0 if self.spin(timeout, lambda: self.mode in names) else None


def check_reaction(v, name, dt, limit):
    check(name, dt is not None and dt <= limit, f'{dt:.1f} s' if dt is not None else f'sigue en {v.mode}')


def check_coming_home(v):
    d0 = v.distance_to_hub()
    v.spin(40, lambda: v.distance_to_hub() < 5)
    check('vuelve hacia el hub', v.distance_to_hub() < d0 - 10, f'de {d0:.0f} m a {v.distance_to_hub():.0f} m')


# -------------------------------------------------------------------- casos

def case_load(v):
    loader = v.load()
    other = FcuLink('udpin:127.0.0.1:14540', component_id=193)
    v.obc.close()
    other.poll(1.0)
    other.set_param('GF_ACTION', 1)
    check('detecta un parámetro cambiado por otro', loader.recheck_params().state == L.MODIFIED, loader.status.message)
    check('lo corrige al volver a cargar', loader.load().state == L.VERIFIED, loader.status.message)
    other.upload(FENCE, v.plan.fence_items()[:len(v.plan.fences[0][1])])   # sin las zonas prohibidas
    v.link.poll(2.5)
    check('detecta una geovalla cambiada por otro', loader.watch().state == L.MODIFIED, loader.status.message)
    check('la corrige al volver a cargar', loader.load().state == L.VERIFIED, loader.status.message)


def case_speed(v):
    limit = v.plan_param('MPC_XY_VEL_MAX')
    v.spin(3.0)
    v.link.poll(2.0)
    # Con el arrastre por defecto de SIH (1 N por m/s) el dron no pasa de unos 10 m/s y el límite no actuaría
    v.set_param('SIH_KDV', 0.3)
    v.set_param('MPC_XY_VEL_ALL', 18.0)    # otra estación lo había subido: PX4 pasa a 18 m/s todos sus límites
    v.spin(1.0)
    before = v.link.read_param('MPC_XY_VEL_MAX')
    check('punto de partida: PX4 admite más que el límite', before > limit + 2, f'MPC_XY_VEL_MAX = {before:.1f}')
    v.load()
    if not v.fly_cruise():
        return

    def top_speed(duration, until=None):
        top, end = 0.0, time.time() + duration
        while time.time() < end and not (until and until()):
            v.spin(0.1)
            top = max(top, v.speed)
        return top

    def check_top(name, top):
        # Por debajo de limit - 1 la prueba no habría llegado a exigir el límite
        check(name, limit - 1.0 <= top <= limit + 0.5, f'máxima {top:.1f} m/s, límite {limit:.1f}')

    v.goto(v.hub[0] + 220 / 111194.9, v.hub[1], CRUISE_M, speed=20)
    check_top('destino ordenado a 20 m/s', top_speed(40, lambda: v.local()[0] > 212))
    v.stick = (0, 0, 500)
    v.spin(1.0)
    v.command(M.MAV_CMD_DO_SET_MODE, 1, 3, 0)
    check('el piloto toma el control en Posición', v.spin(5, lambda: v.mode == 'POSICION'), str(v.mode))
    v.stick = (-1000, 0, 500)
    check_top('mando a fondo en Posición', top_speed(25, lambda: v.local()[0] < 20))


def lose_c2(v, companion_too):
    v.load()
    if not v.fly_cruise():
        return
    v.gcs_on = False
    v.obc_on = not companion_too
    log('enlace con tierra cortado' + (' y companion caído' if companion_too else ''))
    limit = HEARTBEAT_S + DL_LOSS_S + FAIL_ACT_S + MARGIN_S
    dt = v.wait_mode(['REGRESO'], limit + 10)
    check_reaction(v, f'regreso en menos de {limit:.1f} s', dt, limit)
    check('no regresa antes de COM_DL_LOSS_T', dt is not None and dt >= DL_LOSS_S - 1.5, f'{dt or 0:.1f} s')
    check_coming_home(v)


def case_sim09(v):
    v.load()
    if not v.fly_cruise():
        return
    v.up = DegradedLink(0.4, 0.4, 0.3, seed=1)
    v.down = DegradedLink(0.4, 0.4, 0.3, seed=2)
    log('enlace degradado: 400-800 ms por sentido y 30 % de pérdidas')
    v.spin(2)
    v.pos_times.clear()
    modes = len(v.history)
    v.spin(25)
    gaps = [b - a for a, b in zip(v.pos_times, v.pos_times[1:])]
    check('posición en tierra con huecos de 1 s como máximo', gaps and max(gaps) <= 1.0,
          f'{len(gaps) / 25:.1f} Hz, hueco máximo {max(gaps or [99]):.2f} s')
    check('sin cambio de modo por el enlace degradado', len(v.history) == modes and v.mode == 'HOLD', v.mode)


def case_sim10(v):
    v.load()
    if not v.fly_cruise():
        return
    v.set_param('SIM_GPS_USED', 0)
    log('GNSS perdido')
    dt = v.wait_mode(['ATERRIZAJE', 'DESCENSO', 'ALTITUD', 'TERMINACION'], 40)
    check_reaction(v, f'contingencia en menos de {GNSS_LIMIT_S:.0f} s (TBD-3 sin fijar)', dt, GNSS_LIMIT_S)
    check('aterriza o desciende sin terminar el vuelo', v.mode in ('ATERRIZAJE', 'DESCENSO'), str(v.mode))


def case_sim12(v):
    v.load()
    if not v.fly_cruise():
        return
    north, south = (max(v.local(*p)[0] for p in v.plan.fences[0][1]), min(v.local(*p)[0] for p in v.plan.fences[0][1]))
    outside = (v.hub[0] + (south - 50) / 111194.9, v.hub[1])
    n_texts = len(v.texts)
    v.goto(*outside, CRUISE_M)
    v.spin(4)
    check('PX4 rechaza un destino fuera de la geovalla', any('eofence' in t for t in v.texts[n_texts:]),
          str([t.strip() for t in v.texts[n_texts:]]))
    check('y no cambia de rumbo hacia él', v.local()[0] > 20, f'{v.local()[0]:.0f} m al norte')
    # El piloto lo saca a mano, en modo Posición. El mando va en ejes del cuerpo y el morro mira al norte
    v.stick = (0, 0, 500)
    v.spin(1.0)
    v.command(M.MAV_CMD_DO_SET_MODE, 1, 3, 0)
    check('el piloto toma el control en Posición', v.spin(5, lambda: v.mode == 'POSICION'), str(v.mode))
    v.stick = (1000, 0, 500)
    dt = v.wait_mode(['REGRESO'], 50)
    at = v.local()[0]
    check('regreso al cruzar el límite', dt is not None, f'a {at - north:+.1f} m del límite norte')
    # El mando sigue como estaba: moverlo durante el regreso devuelve el control al piloto (COM_RC_OVERRIDE)
    worst = at
    end = time.time() + 15
    while time.time() < end:
        v.spin(0.2)
        worst = max(worst, v.local()[0])
    check('vuelve dentro del volumen', v.local()[0] < north, f'rebasó {max(0.0, worst - north):.1f} m')


def case_sim17(v):
    v.set_param('SIM_BAT_DRAIN', 3600.0)
    v.load()
    if not v.fly_cruise():
        return
    v.set_param('SIM_BAT_MIN_PCT', 6.0)   # entre BAT_EMERGEN_THR (5 %) y BAT_CRIT_THR (7 %)
    v.set_param('SIM_BAT_DRAIN', 20.0)
    log('batería bajando hasta el umbral crítico')
    dt = v.wait_mode(['REGRESO', 'ATERRIZAJE'], 45)
    check('regreso o aterrizaje por batería', dt is not None, f'{v.mode}')
    if v.mode == 'REGRESO':
        check_coming_home(v)


def case_sim18(v):
    # Con 0, PX4 acepta la inyección pero no para el motor. SIH no da telemetría de ESC: PX4 no llega a saber del fallo
    v.set_param('CA_FAILURE_MODE', 1)
    v.load()
    if not v.fly_cruise():
        return
    h0 = v.height()
    v.command(M.MAV_CMD_INJECT_FAILURE, M.FAILURE_UNIT_SYSTEM_MOTOR, M.FAILURE_TYPE_OFF, 1)   # exige SYS_FAILURE_EN
    v.spin(2, lambda: v.acks)
    check('PX4 acepta parar el motor 1', (M.MAV_CMD_INJECT_FAILURE, 0) in v.acks, str(v.acks))
    v.spin(20, lambda: v.height() < 2)
    # Sin pérdida de altura el fallo no se habría llegado a producir y no habría nada que registrar
    check('el fallo tiene efecto en el vuelo', v.height() < h0 - 5, f'de {h0:.0f} m a {v.height():.0f} m')
    log(f'resultado (informativo): de {h0:.0f} m a {v.height():.0f} m, modo {v.mode}, armado {v.armed}')
    check('resultado registrado (ADR-005: sin criterio de paso)', True, f'altura final {v.height():.0f} m, modo {v.mode}')


CASES = {'load': case_load, 'velocidad': case_speed, 'sim08': lambda v: lose_c2(v, False), 'sim09': case_sim09, 'sim10': case_sim10,
         'sim12': case_sim12, 'sim16b': lambda v: lose_c2(v, True), 'sim17': case_sim17, 'sim18': case_sim18}


def read_plan(path):
    with open(path) as f:
        d = json.load(f)
    return FcuPlan(d['plan_hash'], [(x['inclusion'], [tuple(p) for p in x['vertices']]) for x in d['fences']],
                   [tuple(x) for x in d['mission']], d['params'])


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in CASES:
        print(__doc__)
        return 2
    vehicle = Vehicle(read_plan(sys.argv[2]))
    CASES[sys.argv[1]](vehicle)
    return finish(sys.argv[1])


if __name__ == '__main__':
    sys.exit(main())
