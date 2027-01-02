#!/usr/bin/env python3
"""Escenarios del hito S5 con todos los nodos de drone-ros (s5.launch.py), PX4 SITL y el FTS simulado.

  python3 s5_scenarios.py fts_mision OPS_DIR VOLUMEN.bin OTRO_VOLUMEN.bin FTS_SIM PTY
      No deja despegar sin el FTS probado, armado y con el volumen de la misión; con él, misión completa sin que actúe.
  python3 s5_scenarios.py fts_fallo ...
      El FTS se queda sin alimentación en crucero: los motores siguen y el dron regresa (ADR-004, SR-FTS-005, SR-MSN-015-D).
  python3 s5_scenarios.py fts_corte ...
      El piloto termina el vuelo en crucero: la misión deja de mandar y tierra recibe la causa.

Normalmente se lanzan con scripts/run_s5.sh. Sale con código 0 si el escenario pasa.
"""

import sys
import threading
import time

import s4_scenarios as S4
from drone_interfaces.msg import FtsStatus, HealthStatus
from drone_interfaces.srv import MissionCommand
from px4_msgs.msg import VehicleStatus

import fts_world as W

S = S4.S
check, log = S.check, S.log
RETURN_LIMIT_S = 5.0    # límite de la prueba: 1 s sin tramas de I-08 + 1 s de confirmación + reacción de PX4, con margen
CONTINGENCY = 7


class Gcs(S4.Gcs):
    PREFIXES = S4.Gcs.PREFIXES + ('FTS',)


class Scenario:
    def __init__(self, name, volume, other_volume, fts_sim, pty):
        self.name, self.volume = name, volume
        self.node, mav = S.connect()
        self.watch = S4.Watch(self.node)
        self.fts = None
        self.node.create_subscription(FtsStatus, '/drone/fts/status', lambda m: setattr(self, 'fts', m), 10)
        self.gcs = Gcs(mav)
        threading.Thread(target=self.gcs.run, daemon=True).start()
        threading.Thread(target=self.gcs.heartbeat, daemon=True).start()
        self.w = W.FtsWorld(fts_sim, other_volume if name == 'fts_mision' else volume, pty, f'{name}.fts.log')
        self.w.start()

    def finish(self):
        if self.w.proc:
            self.w.power_off()
        S.finish(self.name)

    def blockers(self):
        return [b for b in self.node.state.preflight_blockers if 'FTS' in b] if self.node.state else None

    def refused(self, what):
        """Con todo lo demás listo, el FTS es lo único que impide el inicio."""
        ok = self.node.wait(lambda: self.node.state and self.blockers() and len(self.node.state.preflight_blockers) == len(self.blockers()), 90)
        res = self.node.call(self.node.mission_cmd, MissionCommand.Request(command=MissionCommand.Request.START))
        check(f'no deja iniciar: {what}', ok and res is not None and not res.accepted, res.message if res else 'sin respuesta')

    def start(self):
        if self.name == 'fts_mision':
            self.refused('sin FTS')
            self.w.power_on()
            self.node.wait(lambda: self.fts and self.fts.receiving, 10)
            self.refused('FTS encendido sin armar')
            self.w.test_and_arm()
            check('FTS armado', self.node.wait(lambda: self.fts.healthy, 10), self.fts.reason)
            self.refused('FTS con el volumen de otra operación')
            self.w.a = W.LOW
            self.w.power_off()
        self.w.power_on(self.volume)
        self.w.test_and_arm()
        ready = self.node.wait(lambda: self.node.state is not None and self.node.state.ready_to_start, 90)
        check('prevuelo listo con el FTS armado y su volumen', ready,
              str(list(self.node.state.preflight_blockers)) if self.node.state else 'sin estado de mission_manager')
        check('tierra recibe el armado del FTS', self.node.wait(lambda: 'FTS ARMADO' in self.gcs.texts, 5), str(self.gcs.texts))
        check('health_monitor da el FTS por armado y sano', self.node.wait(
            lambda: self.watch.health and self.watch.health.fts_state == HealthStatus.FTS_ARMED and self.watch.health.fts_healthy, 5))
        if not ready:
            self.finish()
        res = self.node.call(self.node.mission_cmd, MissionCommand.Request(command=MissionCommand.Request.START))
        check('START aceptado', bool(res and res.accepted), res.message if res else '')

    def height(self):
        return self.w.truth.alt * 1e-3 - 150.0

    def cruise(self):
        ok = self.node.wait(lambda: self.node.state.state == S4.CRUISE and self.node.state.distance_to_target_m > 30.0, 120)
        check('en crucero con el FTS armado', ok and self.w.cut_t is None, S.STATE_NAMES[self.node.state.state])
        if not ok:
            self.finish()
        time.sleep(2.0)


def run_mission(s, ops_dir):
    z = S.load_zone(ops_dir)
    s.start()
    reached = s.node.wait(lambda: s.node.state.state == S4.DROP, 200)
    check('llegó a DROP', reached, S.STATE_NAMES[s.node.state.state])
    if not reached:
        s.finish()
    s.node.wait(lambda: any(f"{z['hash'] & 0xFFFFFFFF:08X}" in t for t in s.gcs.texts), 10)
    s.gcs.send_confirmation(*S.confirm_params(z['hash']))
    check('misión terminada (COMPLETED) con la carga liberada',
          s.node.wait(lambda: s.node.state.state == S4.COMPLETED, 200) and s.node.state.drop_result == 1,
          S.STATE_NAMES[s.node.state.state])
    check('el FTS no ha actuado y sigue sano', s.w.cut_t is None and s.fts.healthy, s.fts.reason)
    s.finish()


def run_failure(s):
    s.start()
    s.cruise()
    s.w.power_off()
    t0 = time.time()
    log('  FTS sin alimentación')
    returned = s.node.wait(lambda: s.watch.nav.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_RTL, 20)
    dt = time.time() - t0
    check(f'PX4 regresa en menos de {RETURN_LIMIT_S:.0f} s', returned and dt < RETURN_LIMIT_S, f'{dt:.1f} s')
    check('lo ordena mission_manager por el FTS', 'FTS' in s.node.state.cause, s.node.state.cause)
    check('los motores siguen', s.w.cut_t is None and s.height() > 30, f'a {s.height():.0f} m')
    check('aviso al piloto', s.node.wait(lambda: any(t.startswith('FTS NO SANO') for t in s.gcs.texts), 5), str(s.gcs.texts[-2:]))
    check('aterriza y desarma', s.node.wait(lambda: s.watch.nav.arming_state == VehicleStatus.ARMING_STATE_DISARMED, 180))
    check('no se puede volver a iniciar sin FTS', s.node.wait(lambda: bool(s.blockers()), 5), str(s.blockers()))
    s.finish()


def run_cut(s):
    s.start()
    s.cruise()
    s.w.b = W.HIGH
    check('el FTS corta los motores', s.node.wait(lambda: s.w.cut_t is not None, 3))
    check('la misión pasa a CONTINGENCY', s.node.wait(lambda: s.node.state.state == CONTINGENCY, 3) and 'FTS' in s.node.state.cause,
          f'{S.STATE_NAMES[s.node.state.state]}: {s.node.state.cause}')
    check('tierra recibe la causa', s.node.wait(lambda: 'FTS DISPARADO: orden del piloto' in s.gcs.texts, 5), str(s.gcs.texts[-2:]))
    check('health_monitor lo da por disparado', s.node.wait(lambda: s.watch.health.fts_state == HealthStatus.FTS_TRIGGERED, 3))
    check('cae al suelo', s.node.wait(lambda: s.height() < 0.5, 12), f'a {s.height():.0f} m')
    s.finish()


def main():
    if len(sys.argv) != 7 or sys.argv[1] not in ('fts_mision', 'fts_fallo', 'fts_corte'):
        print(__doc__)
        return 2
    name, ops_dir, volume, other, fts_sim, pty = sys.argv[1:]
    s = Scenario(name, volume, other, fts_sim, pty)
    if name == 'fts_mision':
        run_mission(s, ops_dir)
    elif name == 'fts_fallo':
        run_failure(s)
    else:
        run_cut(s)
    return 1


if __name__ == '__main__':
    sys.exit(main())
