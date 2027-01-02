#!/usr/bin/env python3
"""Datos de los casos S5: los de S4 con un volumen de contingencia pequeño, 40 m por fuera del operacional.

    python3 tests/make_s5_data.py SALIDA [OPS_DIR]      # OPS_DIR por defecto: $OPS_DIR (env_native.sh)

Con el volumen real, a 556 m del operacional, llegar hasta él llevaría minutos. Son ficheros de prueba: no se versionan.
"""

import json
import os
import subprocess
import sys

import yaml
from make_s4_data import VOLUME, ring

MARGIN_M = 40
CONTINGENCY = (VOLUME[0] - MARGIN_M, VOLUME[1] + MARGIN_M, VOLUME[2] - MARGIN_M, VOLUME[3] + MARGIN_M)


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    here = os.path.dirname(os.path.abspath(__file__))
    rc = subprocess.run([sys.executable, os.path.join(here, 'make_s4_data.py'), *sys.argv[1:3]]).returncode
    if rc:
        return rc
    ops_dir = os.path.join(sys.argv[1], 'ops')
    with open(os.path.join(ops_dir, 'toulouse.yaml')) as f:
        ops = yaml.safe_load(f)
    path = os.path.join(ops_dir, ops['geojson'])
    with open(path) as f:
        data = json.load(f)
    for feature in data['features']:
        if feature['properties']['role'] == 'contingency_volume':
            feature['geometry']['coordinates'] = ring(ops['hub'], *CONTINGENCY)
    with open(path, 'w') as f:
        json.dump(data, f, indent=1)
    print(f'Datos S5 en {sys.argv[1]}: volumen de contingencia {CONTINGENCY} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
