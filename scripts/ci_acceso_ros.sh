#!/usr/bin/env bash
# drone-sim — acceso de la CI a drone-ros (solo para GitHub Actions; en el portátil no hace falta).
#
# El GITHUB_TOKEN de un workflow de drone-sim solo sirve para drone-sim. Si drone-ros es privado hace falta
# una deploy key de solo lectura de drone-ros, guardada en drone-sim como secreto DRONE_ROS_DEPLOY_KEY.
# Si drone-ros es público, no hace falta nada.
#
# Entrada: DRONE_ROS_DEPLOY_KEY (puede ir vacía). Salida: ros_sha en GITHUB_OUTPUT (commit que se va a probar).
# Falla al momento y dice qué falta, en vez de fallar tras compilar PX4.

set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GIT_TERMINAL_PROMPT=0

read -r url ref < <(python3 - "${REPO_DIR}/drone.repos" <<'PYEOF'
import sys, yaml
with open(sys.argv[1]) as f:
    e = yaml.safe_load(f)["repositories"]["ros2_ws/src/drone-ros"]
print(e["url"], e["version"])
PYEOF
)

if [ -n "${DRONE_ROS_DEPLOY_KEY:-}" ]; then
    dir="${RUNNER_TEMP:?}/drone_ros_ssh"
    mkdir -p "${dir}"
    (umask 077; printf '%s\n' "${DRONE_ROS_DEPLOY_KEY}" > "${dir}/key")
    # Clave pública de github.com (docs.github.com, "GitHub's SSH key fingerprints")
    echo "github.com ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOMqqnkVzrm0SdG6UOoqKLsabgH5C9okWi0dh2l9GKJl" > "${dir}/known_hosts"
    # Solo drone-ros pasa a SSH; los demás repositorios siguen por HTTPS
    git config --global "url.git@github.com:${url#https://github.com/}.insteadOf" "${url}"
    git config --global core.sshCommand \
        "ssh -i ${dir}/key -o IdentitiesOnly=yes -o StrictHostKeyChecking=yes -o UserKnownHostsFile=${dir}/known_hosts"
fi

if ! refs="$(git ls-remote "${url}")"; then
    echo "::error::No se puede leer ${url}. Si es privado, falta el secreto DRONE_ROS_DEPLOY_KEY en drone-sim o no es válido (ver README_NATIVE.md, «Repositorios privados»)."
    exit 1
fi
# Rama o tag; si la versión es un commit, se usa tal cual
sha="$(awk -v r="${ref}" '$2=="refs/heads/"r || $2=="refs/tags/"r {print $1; exit}' <<< "${refs}")"
sha="${sha:-${ref}}"
echo "drone-ros: ${ref} = ${sha}"
echo "ros_sha=${sha}" >> "${GITHUB_OUTPUT:-/dev/null}"
