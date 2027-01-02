#!/usr/bin/env python3
"""Datos de los casos S4: los de S3 con un volumen operacional pequeño y una zona prohibida cerca de la ruta.

    python3 tests/make_s4_data.py SALIDA [OPS_DIR]      # OPS_DIR por defecto: $OPS_DIR (env_native.sh)

Con el volumen real, llegar al límite llevaría varios minutos. Son ficheros de prueba: no se versionan ni sustituyen a
ops/ ni missions/ de drone-ros.
"""

import json
import math
import os
import subprocess
import sys

import yaml

M_PER_DEG_LAT = 111194.9
VOLUME = (-100, 250, -200, 200)   # sur, norte, oeste, este respecto al hub, en metros
NO_FLY = (60, 120, 100, 150)


def ring(hub, south, north, west, east):
    """Coordenadas GeoJSON de un rectángulo dado en metros respecto al hub."""
    per_deg_lon = M_PER_DEG_LAT * math.cos(math.radians(hub['lat']))
    corners = [(south, west), (south, east), (north, east), (north, west), (south, west)]
    return [[[hub['lon'] + e / per_deg_lon, hub['lat'] + n / M_PER_DEG_LAT] for n, e in corners]]


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    here = os.path.dirname(os.path.abspath(__file__))
    rc = subprocess.run([sys.executable, os.path.join(here, 'make_s3_data.py'), *sys.argv[1:3]]).returncode
    if rc:
        return rc
    ops_dir = os.path.join(sys.argv[1], 'ops')
    with open(os.path.join(ops_dir, 'toulouse.yaml')) as f:
        ops = yaml.safe_load(f)
    hub = ops['hub']
    path = os.path.join(ops_dir, ops['geojson'])
    with open(path) as f:
        data = json.load(f)

    # Los puntos de aterrizaje de emergencia reales quedarían fuera del volumen de prueba
    data['features'] = [x for x in data['features'] if x['properties']['role'] != 'emergency_landing']
    for feature in data['features']:
        if feature['properties']['role'] == 'operational_volume':
            feature['geometry']['coordinates'] = ring(hub, *VOLUME)
        elif feature['properties']['role'] == 'no_fly':
            feature['geometry']['coordinates'] = ring(hub, *NO_FLY)
    with open(path, 'w') as f:
        json.dump(data, f, indent=1)
    print(f'Datos S4 en {sys.argv[1]}: volumen {VOLUME} m y zona prohibida {NO_FLY} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
