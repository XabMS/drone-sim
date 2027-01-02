# shellcheck shell=bash
# Vehículo simulado en SIH: X500 V2 con 1 kg de carga. Se usa con `source`. Lo que ya esté definido en el entorno manda.
#
# Masa y batería: DOC-08 §4. El resto son ESTIMACIONES sin medir (README_S6.md). Los valores de energía deben coincidir con
# energy.* de drone_mission/config/mission_manager.yaml (drone-ros).
_veh() { [ -n "${!1:-}" ] || export "$1=$2"; }

_veh PX4_PARAM_SIH_MASS 3.0          # kg con carga; al soltar, el escenario la baja a 2,0
_veh PX4_PARAM_SIH_IXX 0.05
_veh PX4_PARAM_SIH_IYY 0.05
_veh PX4_PARAM_SIH_IZZ 0.06
_veh PX4_PARAM_SIH_T_MAX 12.5        # N por motor: unos 1,3 kg con 4S a los 20 A del ESC
_veh PX4_PARAM_SIH_Q_MAX 0.2
_veh PX4_PARAM_MPC_THR_HOVER 0.59    # 29,4 N de 50
# Arrastre: lineal (rotores) más cuadrático (fuselaje y caja). A 12 m/s son unos 6 N
_veh PX4_PARAM_SIH_KDV 0.3
_veh PX4_PARAM_SIH_CDA 0.03
# Consumo eléctrico y batería 4S 5000 mAh
_veh PX4_PARAM_SIH_DISK_AREA 0.2027
_veh PX4_PARAM_SIH_PWR_EFF 0.45
_veh PX4_PARAM_SIH_PWR_AUX 15.0
_veh PX4_PARAM_SIM_BAT_ENERGY 74.0
_veh PX4_PARAM_SIM_BAT_MIN_PCT 0.0
# Estimación de viento de EKF2 a partir del arrastre: coeficientes del dron con carga (KDV/masa y masa/CDA). Tras soltar,
# con menos masa, EKF2 exagera el viento; para entonces ya está regresando
_veh PX4_PARAM_EKF2_DRAG_CTRL 1
_veh PX4_PARAM_EKF2_MCOEF 0.10
_veh PX4_PARAM_EKF2_BCOEF_X 100.0
_veh PX4_PARAM_EKF2_BCOEF_Y 100.0
unset -f _veh
