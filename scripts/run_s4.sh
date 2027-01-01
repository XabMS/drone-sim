#!/usr/bin/env bash
# Lanza los casos de contingencia del hito S4, cada uno con un PX4 SITL (SIH) limpio. Requiere `source env_native.sh`.
#
#   ./scripts/run_s4.sh                    # todos (unos 16 min)
#   ./scripts/run_s4.sh sim08 sim12        # solo estos
#
# load velocidad sim08 sim09 sim10 sim12 sim16b sim17 sim18 prueban PX4 con la geovalla, la misión y los parámetros que carga
# drone_fcu_loader (SR-MSN-003), sin nodos de ROS 2. mision y sim16a arrancan además el agente XRCE y todos los nodos con
# s4.launch.py. Deja los logs en logs/s4_<fecha>/ y sale con código distinto de 0 si algún caso falla.
set -uo pipefail

: "${DRONE_SIM_DIR:?Haz antes: source env_native.sh}"
: "${PX4_DIR:?Haz antes: source env_native.sh}"
REPO="${DRONE_SIM_DIR}"
LOG_DIR="${LOG_DIR:-${REPO}/logs}"
BUILD="${PX4_DIR}/build/px4_sitl_default"
CASES=("$@")
[ "${#CASES[@]}" -gt 0 ] || CASES=(load velocidad sim08 sim09 sim10 sim12 sim16b sim17 sim18 mision sim16a)

OUT="${LOG_DIR}/s4_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT}"
SUMMARY="${OUT}/summary.txt"

[ -x "${BUILD}/bin/px4" ] || { echo "Falta ${BUILD}/bin/px4: ./scripts/setup_native.sh px4build" >&2; exit 1; }
if pgrep -f 'bin/px4' >/dev/null; then
    echo "Ya hay un PX4 en marcha y usaría los mismos puertos: ciérralo antes." >&2
    exit 1
fi
python3 "${REPO}/tests/make_s4_data.py" "${OUT}/data" "${OPS_DIR}" || exit 1
ros2 run drone_core drone_fcu_plan "${OUT}/data/ops" "${OUT}/data/missions" s3_short > "${OUT}/plan.json" || exit 1
read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT < <(python3 -c '
import sys, yaml
h = yaml.safe_load(open(sys.argv[1]))["hub"]
print(h["lat"], h["lon"], h["alt_m"])' "${OUT}/data/ops/toulouse.yaml")
export PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
# El arrastre de serie de SIH (1 N por m/s, con 1 kg) no deja pasar de unos 10 m/s: con 0,3 vuela a 12 m/s con unos 20° de
# inclinación
export PX4_PARAM_SIH_KDV="${PX4_PARAM_SIH_KDV:-0.3}"

PX4_PID=""
NODE_PIDS=()
stop_nodes() {   # cada uno va en su propio grupo de procesos
    local pid
    for pid in "${NODE_PIDS[@]}"; do kill -TERM -- "-${pid}" 2>/dev/null; done
    for pid in "${NODE_PIDS[@]}"; do wait "${pid}" 2>/dev/null; done
    NODE_PIDS=()
}
stop_px4() {
    stop_nodes
    [ -n "${PX4_PID}" ] || return 0
    kill "${PX4_PID}" 2>/dev/null
    wait "${PX4_PID}" 2>/dev/null
    PX4_PID=""
}
trap stop_px4 EXIT

start_nodes() {
    setsid MicroXRCEAgent udp4 -p 8888 > "${OUT}/$1.agent.log" 2>&1 &
    NODE_PIDS+=($!)
    setsid ros2 launch drone_fcu_loader s4.launch.py city:=toulouse mission_id:=s3_short \
        ops_dir:="${OUT}/data/ops" missions_dir:="${OUT}/data/missions" > "${OUT}/$1.nodes.log" 2>&1 &
    NODE_PIDS+=($!)
}

run_case() {
    local name="$1" work="${OUT}/$1.px4" rc
    local cmd=(timeout 240 python3 "${REPO}/tests/sitl_fcu_contingency_test.py" "${name}" "${OUT}/plan.json")
    mkdir -p "${work}"   # directorio de trabajo nuevo: sin parámetros ni geovalla de otro caso
    ( cd "${work}" && PX4_SIM_MODEL=sihsim_quadx exec "${BUILD}/bin/px4" -d "${BUILD}/etc" -w "${work}" ) \
        > "${OUT}/${name}.px4.log" 2>&1 < /dev/null &
    PX4_PID=$!
    case "${name}" in
        mision|sim16a)
            start_nodes "${name}"
            cmd=(timeout 400 python3 "${REPO}/scripts/s4_scenarios.py" "${name}" "${OUT}/data/ops") ;;
    esac
    "${cmd[@]}" > "${OUT}/${name}.log" 2>&1
    rc=$?
    stop_px4
    return "${rc}"
}

failed=0
: > "${SUMMARY}"
for name in "${CASES[@]}"; do
    echo "=== ${name} ($(date +%T)) ===" | tee -a "${SUMMARY}"
    run_case "${name}"
    rc=$?
    sed -n '/^RESUMEN/,$p' "${OUT}/${name}.log" | tee -a "${SUMMARY}"
    if [ "${rc}" -ne 0 ]; then
        failed=$((failed + 1))
        echo "FALLA ${name} (rc=${rc}); logs en ${OUT}" | tee -a "${SUMMARY}"
    fi
done

echo
echo "$(( ${#CASES[@]} - failed )) de ${#CASES[@]} casos pasan. Informe: ${SUMMARY}" | tee -a "${SUMMARY}"
[ "${failed}" -eq 0 ]
