#!/usr/bin/env bash
# Lanza los casos del hito S5 (FTS independiente), cada uno con un PX4 SITL (SIH) limpio. Requiere `source env_native.sh`.
#
#   ./scripts/run_s5.sh                    # todos (unos 10 min)
#   ./scripts/run_s5.sh sim13 fts_fallo    # solo estos
#
# sim11 sim13 sim14 sim15 prueban el FTS contra PX4, sin nodos de ROS 2. fts_mision, fts_fallo y fts_corte arrancan además
# el agente XRCE y todos los nodos con s5.launch.py. El FTS es siempre fts_sim, un proceso aparte que no conoce PX4 ni
# ROS 2. Deja los logs en logs/s5_<fecha>/ y sale con código distinto de 0 si algún caso falla.
set -uo pipefail

: "${DRONE_SIM_DIR:?Haz antes: source env_native.sh}"
: "${PX4_DIR:?Haz antes: source env_native.sh}"
REPO="${DRONE_SIM_DIR}"
LOG_DIR="${LOG_DIR:-${REPO}/logs}"
BUILD="${PX4_DIR}/build/px4_sitl_default"
CASES=("$@")
[ "${#CASES[@]}" -gt 0 ] || CASES=(sim11 sim13 sim14 sim15 fts_mision fts_fallo fts_corte)

OUT="${LOG_DIR}/s5_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT}"
SUMMARY="${OUT}/summary.txt"

[ -x "${BUILD}/bin/px4" ] || { echo "Falta ${BUILD}/bin/px4: ./scripts/setup_native.sh px4build" >&2; exit 1; }
if pgrep -f 'bin/px4' >/dev/null; then
    echo "Ya hay un PX4 en marcha y usaría los mismos puertos: ciérralo antes." >&2
    exit 1
fi
FTS_SIM="$(ros2 pkg prefix drone_fts)/lib/drone_fts/fts_sim" || { echo "Falta drone_fts: ./scripts/setup_native.sh ws" >&2; exit 1; }
python3 "${REPO}/tests/make_s5_data.py" "${OUT}/data" "${OPS_DIR}" || exit 1
ros2 run drone_core drone_fcu_plan "${OUT}/data/ops" "${OUT}/data/missions" s3_short > "${OUT}/plan.json" || exit 1
ros2 run drone_fts drone_fts_config "${OUT}/data/ops" toulouse "${OUT}/volumen.bin" || exit 1
ros2 run drone_fts drone_fts_config "${OPS_DIR}" toulouse "${OUT}/otro_volumen.bin" || exit 1
read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT < <(python3 -c '
import sys, yaml
h = yaml.safe_load(open(sys.argv[1]))["hub"]
print(h["lat"], h["lon"], h["alt_m"])' "${OUT}/data/ops/toulouse.yaml")
export PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
export PX4_PARAM_SIH_KDV="${PX4_PARAM_SIH_KDV:-0.3}"   # ver run_s4.sh
export PX4_PARAM_MAV_USEHILGPS=1                       # solo para sim11, que le da a PX4 un GNSS con deriva
export PYTHONPATH="${REPO}/tests:${PYTHONPATH:-}"

PX4_PID=""
NODE_PIDS=()
stop_all() {
    local pid
    for pid in "${NODE_PIDS[@]}"; do kill -TERM -- "-${pid}" 2>/dev/null; done   # cada uno va en su propio grupo
    for pid in "${NODE_PIDS[@]}"; do wait "${pid}" 2>/dev/null; done
    NODE_PIDS=()
    [ -n "${PX4_PID}" ] || return 0
    kill "${PX4_PID}" 2>/dev/null
    wait "${PX4_PID}" 2>/dev/null
    PX4_PID=""
}
trap stop_all EXIT

run_case() {
    local name="$1" work="${OUT}/$1.px4" pty="${OUT}/$1.pty" rc
    local cmd=(timeout 240 python3 "${REPO}/tests/sitl_fts_test.py" "${name}" "${OUT}/plan.json" "${OUT}/volumen.bin" "${FTS_SIM}" "${BUILD}/bin")
    mkdir -p "${work}"   # directorio de trabajo nuevo: sin parámetros ni geovalla de otro caso
    ( cd "${work}" && PX4_SIM_MODEL=sihsim_quadx exec "${BUILD}/bin/px4" -d "${BUILD}/etc" -w "${work}" ) \
        > "${OUT}/${name}.px4.log" 2>&1 < /dev/null &
    PX4_PID=$!
    case "${name}" in
        fts_*)
            setsid MicroXRCEAgent udp4 -p 8888 > "${OUT}/${name}.agent.log" 2>&1 &
            NODE_PIDS+=($!)
            setsid ros2 launch drone_fts s5.launch.py city:=toulouse mission_id:=s3_short ops_dir:="${OUT}/data/ops" \
                missions_dir:="${OUT}/data/missions" fts_port:="${pty}" > "${OUT}/${name}.nodes.log" 2>&1 &
            NODE_PIDS+=($!)
            cmd=(timeout 400 python3 "${REPO}/scripts/s5_scenarios.py" "${name}" "${OUT}/data/ops" "${OUT}/volumen.bin"
                 "${OUT}/otro_volumen.bin" "${FTS_SIM}" "${pty}") ;;
    esac
    ( cd "${OUT}" && "${cmd[@]}" ) > "${OUT}/${name}.log" 2>&1
    rc=$?
    stop_all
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
