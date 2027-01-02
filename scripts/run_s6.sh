#!/usr/bin/env bash
# Lanza los casos del hito S6 (viento y energía), cada uno con un PX4 SITL (SIH) limpio y todos los nodos. Requiere
# `source env_native.sh`.
#
#   ./scripts/run_s6.sh                # todos (unos 35 min)
#   ./scripts/run_s6.sh sim03 sim04    # solo estos
#
# Vuela sin el FTS (require_fts:=false): lo prueba run_s5.sh. Necesita el PX4 de drone-px4 con viento y consumo en SIH
# (SIH_WIND_N, SIH_DISK_AREA...). El vehículo simulado está en scripts/vehicle_x500.sh. Deja los logs en logs/s6_<fecha>/ y
# sale con código distinto de 0 si algún caso falla.
set -uo pipefail

: "${DRONE_SIM_DIR:?Haz antes: source env_native.sh}"
: "${PX4_DIR:?Haz antes: source env_native.sh}"
REPO="${DRONE_SIM_DIR}"
LOG_DIR="${LOG_DIR:-${REPO}/logs}"
BUILD="${PX4_DIR}/build/px4_sitl_default"
CASES=("$@")
[ "${#CASES[@]}" -gt 0 ] || CASES=(sim01 sim02 sim03 sim03x sim03p sim03b sim04 energia)
declare -A RADIUS=([sim01]=1200 [sim02]=5000 [sim03]=1000 [sim03x]=1000 [sim03p]=1500 [sim03b]=1500 [sim04]=600 [energia]=1000)

OUT="${LOG_DIR}/s6_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${OUT}"
SUMMARY="${OUT}/summary.txt"

[ -x "${BUILD}/bin/px4" ] || { echo "Falta ${BUILD}/bin/px4: ./scripts/setup_native.sh px4build" >&2; exit 1; }
if ! grep -q SIH_DISK_AREA "${BUILD}/parameters.json"; then
    echo "Este PX4 no simula viento ni consumo: actualiza drone-px4 al tag de drone.repos y recompila." >&2
    exit 1
fi
if pgrep -f 'bin/px4' >/dev/null; then
    echo "Ya hay un PX4 en marcha y usaría los mismos puertos: ciérralo antes." >&2
    exit 1
fi
# shellcheck source=scripts/vehicle_x500.sh
source "${REPO}/scripts/vehicle_x500.sh"

PIDS=()
stop_all() {   # cada uno va en su propio grupo de procesos
    local pid
    for pid in "${PIDS[@]}"; do kill -TERM -- "-${pid}" 2>/dev/null; done
    for pid in "${PIDS[@]}"; do wait "${pid}" 2>/dev/null; done
    PIDS=()
}
trap stop_all EXIT

run_case() {
    local name="$1" work="${OUT}/$1.px4" data="${OUT}/$1.data" rc
    [ -n "${RADIUS[${name}]:-}" ] || { echo "Caso desconocido: ${name}" > "${OUT}/${name}.log"; return 2; }
    python3 "${REPO}/tests/make_s6_data.py" "${data}" "${RADIUS[${name}]}" "${OPS_DIR}" > "${OUT}/${name}.log" || return 1
    read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT < <(python3 -c '
import sys, yaml
h = yaml.safe_load(open(sys.argv[1]))["hub"]
print(h["lat"], h["lon"], h["alt_m"])' "${data}/ops/toulouse.yaml")
    export PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
    mkdir -p "${work}"   # directorio de trabajo nuevo: sin parámetros de otro caso
    PX4_SIM_MODEL=sihsim_quadx setsid bash -c 'cd "$2" && exec "$1/bin/px4" -d "$1/etc" -w "$2"' _ "${BUILD}" "${work}" \
        > "${OUT}/${name}.px4.log" 2>&1 < /dev/null &
    PIDS+=($!)
    setsid MicroXRCEAgent udp4 -p 8888 > "${OUT}/${name}.agent.log" 2>&1 &
    PIDS+=($!)
    setsid ros2 launch drone_fcu_loader s4.launch.py city:=toulouse mission_id:=s3_short require_fts:=false \
        ops_dir:="${data}/ops" missions_dir:="${data}/missions" > "${OUT}/${name}.nodes.log" 2>&1 &
    PIDS+=($!)
    timeout 900 python3 "${REPO}/scripts/s6_scenarios.py" "${name}" "${data}/ops" >> "${OUT}/${name}.log" 2>&1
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
