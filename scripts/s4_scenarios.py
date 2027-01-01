#!/usr/bin/env python3
"""Escenarios del hito S4 con todos los nodos de drone-ros (s4.launch.py) y PX4 SITL ya arrancados.

  python3 s4_scenarios.py mision OPS_DIR   # fcu_loader carga PX4, sin ayuda del script; misión completa con suelta real
  python3 s4_scenarios.py sim16a OPS_DIR   # mata mission_manager en crucero: health_monitor ordena el regreso (SR-MSN-013-D)

Normalmente se lanzan con scripts/run_s4.sh. El script hace de estación de tierra: envía su latido, que PX4 exige para armar
con NAV_DLL_ACT=2, y la confirmación del piloto. Sale con código 0 si el escenario pasa.
"""

import os
import signal
import subprocess
import sys
import threading
import time

import s3_scenarios as S
from drone_interfaces.msg import FcuLoadStatus, HealthStatus
from drone_interfaces.srv import MissionCommand
from px4_msgs.msg import VehicleStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

NODES = {'mission_manager', 'config_manager', 'payload_manager', 'pilot_confirm_bridge', 'fcu_loader'}
CRUISE, DROP, COMPLETED = 3, 5, 8
RETURN_LIMIT_S = 5.0   # límite de la prueba: 2 s sin estado de mission_manager + reacción de PX4, con margen
check, finish, log = S.check, S.finish, S.log


class Gcs(S.Gcs):
    PREFIXES = S.Gcs.PREFIXES + ('NODO', 'REGRESO')

    def heartbeat(self):
        while True:
            with self.lock:
                self.mav.mav.heartbeat_send(S.M.MAV_TYPE_GCS, S.M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1.0)


class Watch:
    """Lo que publican fcu_loader, health_monitor y PX4, además de lo que ya escucha S.Ros."""

    def __init__(self, node):
        self.node = node
        self.load = None
        self.health = None
        self.nav = None
        self.ready_early = False   # mission_manager listo sin que fcu_loader hubiera verificado nada
        px4 = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(FcuLoadStatus, '/drone/fcu/load_status', self.on_load, latched)
        node.create_subscription(HealthStatus, '/drone/health/status', lambda m: setattr(self, 'health', m), 10)
        node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', lambda m: setattr(self, 'nav', m), px4)
        node.create_subscription(S.MissionState, '/drone/mission/state', self.on_state, 10)

    def on_load(self, m):
        if self.load is None or m.state != self.load.state:
            log(f'  fcu_loader: {m.state} {m.message}')
        self.load = m

    def on_state(self, m):
        verified = self.load is not None and self.load.state == FcuLoadStatus.STATE_VERIFIED
        self.ready_early |= m.ready_to_start and not verified

    def healthy(self):
        return {n.name for n in self.health.nodes if n.healthy} if self.health else set()


def start():
    node, mav = S.connect()
    watch = Watch(node)
    gcs = Gcs(mav)
    threading.Thread(target=gcs.run, daemon=True).start()
    threading.Thread(target=gcs.heartbeat, daemon=True).start()
    ready = node.wait(lambda: node.state is not None and node.state.ready_to_start, 90)
    check('prevuelo listo con lo que carga fcu_loader', ready,
          str(list(node.state.preflight_blockers)) if node.state else 'sin estado de mission_manager')
    check('no estuvo listo antes de verificar la carga', not watch.ready_early)
    check('health_monitor ve activos los cinco nodos', node.wait(lambda: watch.healthy() == NODES, 10),
          f'faltan {sorted(NODES - watch.healthy())}' if watch.healthy() != NODES else '')
    check('latido del companion visto en tierra', node.wait(lambda: gcs.beats > 0, 10))
    if not ready:
        finish(sys.argv[1])
    res = node.call(node.mission_cmd, MissionCommand.Request(command=MissionCommand.Request.START))
    check('START aceptado', bool(res and res.accepted), res.message if res else '')
    return node, gcs, watch


def run_mission(ops_dir):
    z = S.load_zone(ops_dir)
    node, gcs, watch = start()
    reached = node.wait(lambda: node.state.state == DROP, 200)
    check('llegó a DROP', reached, S.STATE_NAMES[node.state.state])
    if not reached:
        finish('mision')
    node.wait(lambda: any(f"{z['hash'] & 0xFFFFFFFF:08X}" in t for t in gcs.texts), 10)
    gcs.send_confirmation(*S.confirm_params(z['hash']))
    check('misión terminada (COMPLETED)', node.wait(lambda: node.state.state == COMPLETED, 200),
          S.STATE_NAMES[node.state.state])
    check('carga liberada y una sola apertura', node.state.drop_result == 1 and node.dg.release_count == 1,
          f'drop_result={node.state.drop_result} release_count={node.dg.release_count}')
    check('fcu_loader sigue en VERIFIED', watch.load.state == FcuLoadStatus.STATE_VERIFIED, watch.load.message)
    alarms = [t for t in gcs.texts if t.startswith(('NODO INACTIVO', 'REGRESO'))]
    check('sin avisos de nodos ni regreso de health_monitor', not alarms and not watch.health.return_ordered, str(alarms))
    finish('mision')


def run_sim16a():
    node, gcs, watch = start()
    cruising = node.wait(lambda: node.state.state == CRUISE and node.state.distance_to_target_m > 30.0, 120)
    time.sleep(3.0)
    pids = subprocess.run(['pgrep', '-f', 'lib/drone_mission/mission_manager'], capture_output=True, text=True).stdout.split()
    check('en crucero con mission_manager en marcha', cruising and len(pids) == 1, f'procesos={len(pids)}')
    if not cruising or len(pids) != 1:
        finish('sim16a')
    os.kill(int(pids[0]), signal.SIGKILL)
    killed = time.time()
    log('  mission_manager muerto (SIGKILL)')
    returned = node.wait(lambda: watch.nav.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_RTL, 30)
    dt = time.time() - killed
    check(f'PX4 regresa en menos de {RETURN_LIMIT_S:.0f} s', returned and dt < RETURN_LIMIT_S, f'{dt:.1f} s')
    check('lo ordenó health_monitor', node.wait(lambda: watch.health.return_ordered, 3))
    check('aviso al piloto del nodo caído', node.wait(lambda: 'NODO INACTIVO: mission_manager' in gcs.texts, 10), str(gcs.texts))
    check('aviso al piloto del regreso', node.wait(lambda: any(t.startswith('REGRESO') for t in gcs.texts), 5))
    beats = gcs.beats
    time.sleep(3.0)
    check('el latido del companion se corta (SR-MSN-006)', gcs.beats == beats, f'{gcs.beats - beats} latidos en 3 s')
    check('aterriza y desarma', node.wait(lambda: watch.nav.arming_state == VehicleStatus.ARMING_STATE_DISARMED, 180))
    finish('sim16a')


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ('mision', 'sim16a'):
        print(__doc__)
        return 2
    if sys.argv[1] == 'mision':
        run_mission(sys.argv[2])
    else:
        run_sim16a()
    return 1


if __name__ == '__main__':
    sys.exit(main())
