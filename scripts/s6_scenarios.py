#!/usr/bin/env python3
"""Casos del hito S6 (viento y energía) con todos los nodos de drone-ros (s4.launch.py) y PX4 SITL ya arrancados.

  python3 s6_scenarios.py CASO OPS_DIR

  sim01     1.200 m sin viento: misión completa y batería al aterrizar frente a la prevista
  sim02     SIM-02: 5 km. El prevuelo la rechaza por batería (AR-003 NO se cumple con este dron)
  sim03     SIM-03: 1.000 m con 8 m/s y ráfagas de 11 m/s en la peor dirección para la batería
  sim03x    Como sim03 con el viento de costado: desvío de la ruta
  sim03p    1.500 m, el objetivo del prototipo, con el viento de sim03 y una batería 4S de 8.000 mAh y 750 g
  sim03b    Como sim03p con la batería de 5.000 mAh: el prevuelo no la deja iniciar
  sim04     SIM-04: viento previsto fuera de límites (no inicia) y viento que sube en crucero (regresa)
  energia   SR-MSN-005: la batería cae de golpe en crucero: regresa y aterriza con la reserva

Se lanzan con scripts/run_s6.sh, que fija el vehículo simulado (vehicle_x500.sh). El viento y el consumo son modelos con
parámetros SUPUESTOS: que un caso pase dice que el sistema reacciona bien, no que el dron real tenga ese alcance.
"""

import math
import sys
import time

import s3_scenarios as S
import s4_scenarios as S4
from drone_interfaces.msg import EnergyEstimate
from drone_interfaces.srv import MissionCommand
from px4_msgs.msg import BatteryStatus, VehicleGlobalPosition
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

CRUISE, DROP, RETURN, COMPLETED = 3, 5, 6, 8
RESERVE = 0.20             # AR-003
TRACK_LIMIT_M = 5.0        # límite de esta prueba: el margen de SIM-03 está sin fijar en DOC-10
ZONE_LIMIT_M = 3.0         # acceptance_radius_m de mission_manager
ENERGY_ERROR = 0.10        # diferencia admitida entre lo previsto y lo gastado en la simulación
check, finish, log = S.check, S.finish, S.log


class Flight:
    def __init__(self, ops_dir):
        self.zone = S.load_zone(ops_dir)
        self.node, mav = S.connect()
        self.watch = S4.Watch(self.node)
        self.gcs = S4.Gcs(mav)
        S.threading.Thread(target=self.gcs.run, daemon=True).start()
        S.threading.Thread(target=self.gcs.heartbeat, daemon=True).start()
        self.battery_wh, self.empty_kg = 74.0, 2.0      # 4S 5000 mAh, como en vehicle_x500.sh
        self.energy = self.pos = self.home = None
        self.remaining = self.landing = None
        self.track = []            # desvío lateral en crucero y regreso, m
        self.over_zone = []        # distancia al centro de la zona durante DROP, m
        self.wind = []             # viento medio estimado con la carga, m/s
        px4 = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(EnergyEstimate, '/drone/energy/estimate', self.on_energy, best)
        self.node.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_battery, px4)
        self.node.create_subscription(VehicleGlobalPosition, '/fmu/out/vehicle_global_position', self.on_position, px4)
        self.params = self.node.create_client(SetParameters, '/mission_manager/set_parameters')

    def on_energy(self, m):
        self.energy = m
        if m.wind_valid and self.node.state and self.node.state.state in (CRUISE, DROP):
            self.wind.append(m.wind_mps)

    def on_battery(self, m):
        # El simulador vuelve al 100 % al desarmar: vale la última lectura armado
        self.remaining = m.remaining
        if self.watch.nav and self.watch.nav.arming_state == 2:
            self.landing = m.remaining if self.landing is None else min(self.landing, m.remaining)

    def on_position(self, m):
        self.pos = m
        state = self.node.state.state if self.node.state else 0
        if state == 0 or self.home is None:
            self.home = (m.lat, m.lon, m.alt)
            return
        per_lon = S.M_PER_DEG_LAT * math.cos(math.radians(self.home[0]))
        east = (m.lon - self.zone['lon']) * per_lon
        north = (m.lat - self.zone['lat']) * S.M_PER_DEG_LAT
        if state == DROP:
            self.over_zone.append(math.hypot(east, north))
        elif state in (CRUISE, RETURN) and m.alt - self.home[2] > 30.0:
            self.track.append(abs(east))     # la ruta va en línea recta hacia el norte

    def sim(self, name, value):
        with self.gcs.lock:
            S.T.set_param(self.gcs.mav, name, float(value), False)

    def set_wind(self, speed, gust, from_deg):
        self.sim('SIH_WIND_GST', gust - speed)
        self.sim('SIH_WIND_N', speed * math.cos(math.radians(from_deg)))
        self.sim('SIH_WIND_E', speed * math.sin(math.radians(from_deg)))
        log(f'  viento simulado: {speed} m/s con ráfagas de {gust} desde {from_deg} grados')

    def mount(self, battery_wh, empty_kg, payload_kg=1.0):
        """Cambia la batería, en el simulador y en mission_manager."""
        self.battery_wh, self.empty_kg = battery_wh, empty_kg
        self.sim('SIH_MASS', empty_kg + payload_kg)
        self.sim('SIM_BAT_ENERGY', battery_wh)
        self.set_params({'energy.battery_wh': battery_wh, 'energy.empty_mass_kg': empty_kg})

    def forecast(self, speed, gust, from_deg=-1.0):
        self.set_params({'wind.forecast_mps': speed, 'wind.forecast_gust_mps': gust, 'wind.forecast_from_deg': from_deg})

    def set_params(self, values):
        res = self.node.call(self.params, SetParameters.Request(parameters=[
            Parameter(name=k, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v)))
            for k, v in values.items()]))
        if not res or not all(r.successful for r in res.results):
            check('parámetros de mission_manager aceptados', False, str(values))
        time.sleep(1.5)

    def blockers(self):
        return list(self.node.state.preflight_blockers)

    def ready(self):
        ok = self.node.wait(lambda: self.node.state is not None and self.node.state.ready_to_start, 90)
        check('prevuelo listo', ok, str(self.blockers()) if self.node.state else 'sin estado de mission_manager')
        return ok

    def start(self):
        res = self.node.call(self.node.mission_cmd, MissionCommand.Request(command=MissionCommand.Request.START))
        check('START aceptado', bool(res and res.accepted), res.message if res else '')
        return bool(res and res.accepted)

    def wait_state(self, state, timeout):
        return self.node.wait(lambda: self.node.state.state in (state, COMPLETED), timeout) and self.node.state.state == state

    def deliver(self):
        """De START al aterrizaje con la carga entregada. Devuelve la energía gastada, en Wh."""
        if not self.start():
            return None
        reached = self.wait_state(DROP, 400)
        check('llegó a la zona de suelta', reached, S.STATE_NAMES[self.node.state.state] + ': ' + self.node.state.cause)
        if not reached:
            return None
        self.node.wait(lambda: any(f"{self.zone['hash'] & 0xFFFFFFFF:08X}" in t for t in self.gcs.texts), 10)
        time.sleep(20.0)           # el piloto tarda en confirmar: más tiempo para ver ráfagas sobre la zona
        self.gcs.send_confirmation(*S.confirm_params(self.zone['hash']))
        released = self.node.wait(lambda: self.node.dg.release_count == 1, 15)
        self.sim('SIH_MASS', self.empty_kg)
        check('carga liberada', released)
        check('misión terminada', self.wait_state(COMPLETED, 400), self.node.state.cause)
        check('resultado COMPLETED', self.node.state.result == 1, f'result={self.node.state.result}')
        return (1.0 - self.landing) * self.battery_wh

    def check_battery(self):
        check(f'aterriza con al menos el {RESERVE:.0%} de batería', self.landing is not None and self.landing >= RESERVE,
              f'{self.landing:.1%}')

    def check_flying(self):
        check('desvío máximo de la ruta', bool(self.track) and max(self.track) < TRACK_LIMIT_M, f'{max(self.track, default=math.nan):.1f} m')
        check('se mantiene sobre la zona de suelta', bool(self.over_zone) and max(self.over_zone) < ZONE_LIMIT_M,
              f'{max(self.over_zone, default=math.nan):.1f} m')
        if self.wind:
            log(f'  viento medio estimado con la carga: {min(self.wind):.1f} a {max(self.wind):.1f} m/s')


def expected_wh(f, radius, wind, from_deg):
    """Energía que prevé el modelo de drone_core entregando la carga, con drone_energy."""
    import subprocess
    out = subprocess.run(['ros2', 'run', 'drone_core', 'drone_energy', f'radius={radius}', f'wind={wind}', f'from={from_deg}',
                          f'battery={f.battery_wh}', f'empty_mass={f.empty_kg}'],
                         capture_output=True, text=True, check=True).stdout
    return float(out.split()[0])


def case_delivery(f, radius, wind, gust, from_deg):
    f.set_wind(wind, gust, from_deg)
    f.forecast(wind, gust, from_deg)
    if not f.ready():
        return
    used = f.deliver()
    if used is None:
        return
    f.check_battery()
    expected = expected_wh(f, radius, wind, from_deg)
    check(f'gasto previsto y simulado difieren menos del {ENERGY_ERROR:.0%}', abs(used / expected - 1.0) < ENERGY_ERROR,
          f'previsto {expected:.1f} Wh, simulado {used:.1f} Wh')
    f.check_flying()


def case_prototype(f):
    f.node.wait(lambda: f.node.state is not None, 60)
    f.mount(118.4, 2.23)
    case_delivery(f, 1500, 8.0, 11.0, 180.0)


def case_rejected(f, wind, gust, from_deg=-1.0):
    """Lo único que impide iniciar la misión es la batería. Devuelve la última estimación."""
    f.forecast(wind, gust, from_deg)
    f.node.wait(lambda: f.node.state is not None and f.watch.load is not None and f.watch.load.state == S4.FcuLoadStatus.STATE_VERIFIED, 30)
    f.node.wait(lambda: len(f.blockers()) == 1 and f.energy is not None and math.isfinite(f.energy.remaining_wh), 60)
    check('solo la batería bloquea la misión', len(f.blockers()) == 1 and 'batería insuficiente' in f.blockers()[0],
          str(f.blockers()))
    check('la batería no cubre la misión más la reserva', f.energy.remaining_wh < f.energy.mission_wh + f.energy.reserve_wh,
          f'{f.energy.remaining_wh:.1f} Wh')
    res = f.node.call(f.node.mission_cmd, MissionCommand.Request(command=MissionCommand.Request.START))
    check('START rechazado', bool(res) and not res.accepted, res.message if res else '')
    log(f'  volviendo con la carga necesita {f.energy.mission_wh:.1f} Wh más {f.energy.reserve_wh:.1f} Wh de reserva y la batería '
        f'tiene {f.energy.remaining_wh:.1f} Wh')


def case_sim02(f):
    case_rejected(f, 0.0, 0.0)
    log('  AR-003 (5 km) NO CUMPLIDO con este dron')


def case_sim04(f):
    f.forecast(0.0, 0.0)
    if not f.ready():
        return
    f.forecast(10.0, 11.0)
    check('previsión de 10 m/s: no inicia', any('viento' in b for b in f.blockers()), str(f.blockers()))
    f.forecast(5.0, 13.0)
    check('previsión de ráfagas de 13 m/s: no inicia', any('viento' in b for b in f.blockers()), str(f.blockers()))
    f.forecast(0.0, 0.0)
    if not f.ready() or not f.start():
        return
    check('en crucero', f.wait_state(CRUISE, 90))
    time.sleep(10.0)
    f.set_wind(13.0, 16.0, 90.0)
    t0 = time.time()
    returned = f.wait_state(RETURN, 40)
    check('regresa con el viento fuera de límites', returned and 'viento' in f.node.state.cause,
          f'{time.time() - t0:.1f} s: {f.node.state.cause}')
    check('aterriza en el hub', f.wait_state(COMPLETED, 300), f.node.state.cause)
    f.check_battery()


def case_energy(f):
    f.forecast(0.0, 0.0)
    if not f.ready() or not f.start():
        return
    check('en crucero', f.wait_state(CRUISE, 90))
    f.sim('SIH_PWR_AUX', 4000.0)
    log('  consumo añadido de 4 kW: la batería cae de golpe')
    f.node.wait(lambda: f.energy.remaining_wh - f.energy.needed_to_return_wh - f.energy.reserve_wh < 7.0, 60)
    f.sim('SIH_PWR_AUX', 15.0)
    returned = f.wait_state(RETURN, 120)
    check('regresa por batería justa', returned and 'batería justa' in f.node.state.cause, f.node.state.cause)
    check('aterriza en el hub', f.wait_state(COMPLETED, 300), f.node.state.cause)
    check('la reserva queda casi intacta al aterrizar', f.landing is not None and f.landing > RESERVE - 0.02, f'{f.landing:.1%}')


CASES = {
    'sim01': lambda f: case_delivery(f, 1200, 0.0, 0.0, 0.0),
    'sim02': case_sim02,
    'sim03': lambda f: case_delivery(f, 1000, 8.0, 11.0, 180.0),
    'sim03x': lambda f: case_delivery(f, 1000, 8.0, 11.0, 90.0),
    'sim03p': case_prototype,
    'sim03b': lambda f: case_rejected(f, 8.0, 11.0, 180.0),
    'sim04': case_sim04,
    'energia': case_energy,
}


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in CASES:
        print(__doc__)
        return 2
    CASES[sys.argv[1]](Flight(sys.argv[2]))
    finish(sys.argv[1])
    return 1


if __name__ == '__main__':
    sys.exit(main())
