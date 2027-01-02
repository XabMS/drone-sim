#!/usr/bin/env python3
"""FTS independiente contra PX4 (hito S5, DOC-10 §5). Una simulación limpia por caso.

  python3 sitl_fts_test.py CASO PLAN.json VOLUMEN.bin FTS_SIM PX4_BIN

  sim11  SIM-11: el GNSS de PX4 deriva sin que PX4 lo note -> el FTS, con el suyo, corta al salir del volumen
  sim13  SIM-13: el dron se escapa con la geovalla de PX4 desactivada -> el FTS corta al salir del volumen
  sim14  SIM-14: terminación ordenada por el piloto -> motores cortados
  sim15  SIM-15: señales espurias hacia el FTS -> ninguna corta los motores

VOLUMEN.bin sale de drone_fts_config y PLAN.json de drone_fcu_plan. No usa ROS 2. Normalmente se lanza con
scripts/run_s5.sh. El vuelo lo lleva sitl_fcu_contingency_test.Vehicle; lo que rodea al FTS, fts_world.FtsWorld.
"""

import math
import random
import sys
import tempfile
import time

import fts_world as W
import sitl_fcu_contingency_test as V
from make_s5_data import CONTINGENCY, VOLUME

M, check, log = V.M, V.check, V.log
REACTION_LIMIT_MS = 100.0      # TBD-5
HOLD_S = 0.5                   # persistencia de una orden del piloto (SR-FTS-003)


class Flight(V.Vehicle):
    """Vehículo con el FTS a bordo. local() usa la estimación de PX4; truth(), la posición verdadera."""

    def __init__(self, plan, volume, fts_sim):
        super().__init__(plan)
        self.w = W.FtsWorld(fts_sim, volume, tempfile.mktemp(prefix='fts_'), f'{V.sys.argv[1]}.fts.log')
        self.w.power_on()
        self.w.start()

    def truth(self):
        """(norte, este, altura) verdaderos en metros desde el hub."""
        t = self.w.truth
        return (*self.local(t.lat * 1e-7, t.lon * 1e-7), t.alt * 1e-3 - self.home_alt)

    def cut(self):
        return self.w.cut_t is not None

    def take_off_armed(self):
        self.load()
        self.w.test_and_arm()
        ok = self.fly_cruise()
        check('el FTS no interviene en el despegue ni en crucero', not self.cut())
        return ok

    def check_cut(self, source):
        ms = self.w.reaction_ms(source)
        check(f'orden de corte en menos de {REACTION_LIMIT_MS:.0f} ms (SR-FTS-001)', 0 <= ms < REACTION_LIMIT_MS, f'{ms:.1f} ms')
        h0 = self.truth()[2]
        n0, e0, _ = self.truth()
        t0 = time.time()
        self.spin(12, lambda: self.truth()[2] < 0.5)
        n, e, h = self.truth()
        check('sin motores: cae al suelo', h < 0.5, f'de {h0:.0f} m en {time.time() - t0:.1f} s')
        log(f'  avance desde el corte hasta el suelo: {math.hypot(n - n0, e - e0):.0f} m')
        return n


def outside_fix(fix):
    fix[2] = round(fix[2] + 1000 / W.M_PER_DEG_LAT * 1e7)
    return fix


def case_sim11(v, px4_bin):
    if not v.take_off_armed():
        return
    v.spin(20, lambda: v.local()[0] > 145 and v.speed < 0.5)
    v.w.start_px4_gnss_drift(px4_bin, 4.0)
    log('el GNSS de PX4 deriva hacia el sur')
    modes = len(v.history)
    cut = v.spin(70, v.cut)
    north, est = v.truth()[0], v.local()[0]
    check('el FTS corta', cut, f'real a {north:.0f} m al norte; PX4 cree estar a {est:.0f} m')
    if not cut:
        return
    check('PX4 no lo había detectado: seguía en Hold y dentro de su geovalla',
          len(v.history) == modes and v.mode == 'HOLD' and est < VOLUME[1] - 20, f'{v.mode}')
    check('corta al salir del volumen, no antes', CONTINGENCY[1] - 1 < north < CONTINGENCY[1] + 15,
          f'{north - CONTINGENCY[1]:+.1f} m del límite')
    v.check_cut('gnss')


def case_sim13(v, _px4_bin):
    if not v.take_off_armed():
        return
    v.set_param('GF_ACTION', 0)
    v.stick = (0, 0, 500)
    v.spin(1.0)
    v.command(M.MAV_CMD_DO_SET_MODE, 1, 3, 0)
    check('geovalla de PX4 desactivada y dron sin gobierno hacia el norte', v.spin(5, lambda: v.mode == 'POSICION'), str(v.mode))
    v.stick = (1000, 0, 500)
    crossed = []

    def watch():
        if not crossed and v.truth()[0] > CONTINGENCY[1]:
            crossed.append(time.time())
        return v.cut()
    cut = v.spin(60, watch)
    north = v.truth()[0]
    check('el FTS corta', cut, f'a {north:.0f} m al norte')
    if not cut:
        return
    dt = v.w.cut_t - crossed[0] if crossed else 0.0
    check('corta tras 5 posiciones fuera del volumen', CONTINGENCY[1] < north < CONTINGENCY[1] + 15 and dt < 1.0,
          f'{dt:.2f} s después de cruzarlo, {north - CONTINGENCY[1]:+.1f} m')
    n = v.check_cut('gnss')
    log(f'  cae a {n - CONTINGENCY[1]:.0f} m del límite del volumen de contingencia')


def case_sim14(v, _px4_bin):
    if not v.take_off_armed():
        return
    t0 = time.time()
    v.w.b = W.HIGH
    cut = v.spin(3, v.cut)
    dt = v.w.cut_t - t0 if cut else 99.0
    check(f'corte tras mantener el pulsador {HOLD_S:.1f} s', cut and HOLD_S - 0.03 <= dt < HOLD_S + REACTION_LIMIT_MS * 1e-3, f'{dt:.3f} s')
    if not cut:
        return
    v.w.a = v.w.b = W.LOW
    v.check_cut('rc')


def case_sim15(v, _px4_bin):
    if not v.take_off_armed():
        return
    w, rng = v.w, random.Random(7)
    v.spin(15, lambda: v.speed < 0.5)
    fire = W.crsf_channels(W.HIGH, W.HIGH)

    def quiet(name, seconds=1.0):
        v.spin(seconds)
        check(f'{name}: no corta', not v.cut() and v.truth()[2] > 30, f'a {v.truth()[2]:.0f} m')

    def repeat(seconds, action, period=0.02):
        end = time.time() + seconds
        while time.time() < end:
            action()
            v.spin(period)

    for _ in range(5):
        w.b = W.HIGH
        v.spin(0.35)
        w.b = W.LOW
        v.spin(0.1)
    quiet('pulsaciones de terminación de 0,35 s')
    repeat(3, lambda: w.send_rc(bytes(rng.randrange(256) for _ in range(40))))
    quiet('ruido en la radio')
    repeat(2, lambda: w.send_rc(fire[:-1] + bytes([fire[-1] ^ rng.randrange(1, 256)])))
    quiet('órdenes de terminación con el CRC mal')
    repeat(2, lambda: w.send_rc(fire), period=0.1)
    quiet('órdenes de terminación sueltas entre las del emisor')
    w.radio = False
    quiet('enlace perdido durante 3 s', 3.0)
    w.radio = True
    v.spin(1.0)
    left = [0]

    def few(fix):
        left[0] -= 1
        return outside_fix(fix) if left[0] >= 0 else fix
    for _ in range(3):
        left[0] = 4
        w.gnss = few
        v.spin(0.9)
    quiet('saltos del GNSS de 4 posiciones')

    def poor(fix):
        fix[1], fix[5] = 4, 40000
        return outside_fix(fix)
    w.gnss = poor
    quiet('posiciones fuera pero de mala calidad', 3.0)
    w.gnss = lambda fix: None
    quiet('GNSS perdido durante 3 s', 3.0)
    w.gnss = lambda fix: fix
    v.spin(1.0)
    w.a = W.LOW
    v.spin(0.8)
    w.b = W.HIGH
    quiet('pulsador mantenido con el FTS sin armar', 2.0)
    w.b = W.LOW
    v.spin(0.3)
    w.a = W.HIGH
    v.spin(0.8)
    w.b = W.HIGH
    check('control: con las dos condiciones sí corta', v.spin(2, v.cut))


CASES = {'sim11': case_sim11, 'sim13': case_sim13, 'sim14': case_sim14, 'sim15': case_sim15}


def main():
    if len(sys.argv) != 6 or sys.argv[1] not in CASES:
        print(__doc__)
        return 2
    flight = Flight(V.read_plan(sys.argv[2]), sys.argv[3], sys.argv[4])
    try:
        CASES[sys.argv[1]](flight, sys.argv[5])
    finally:
        flight.w.power_off()
    log(f'mayor hueco del simulador del FTS: {flight.w.max_step_s * 1e3:.0f} ms')
    return V.finish(sys.argv[1])


if __name__ == '__main__':
    sys.exit(main())
