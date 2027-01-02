#!/usr/bin/env python3
"""Datos de los casos S6: los de S3 con la zona de suelta a la distancia que se pida y la altura de crucero de tls_demo_01.

    python3 tests/make_s6_data.py SALIDA RADIO_M [OPS_DIR]      # OPS_DIR por defecto: $OPS_DIR (env_native.sh)

La misión se llama s3_short, como en S3, y va en línea recta hacia el norte. Son ficheros de prueba: no se versionan.
"""

import sys

import make_s3_data as S3


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    radius = float(sys.argv.pop(2))
    S3.ZONE_NORTH_M = radius
    S3.WAYPOINT_NORTH_M = radius / 2
    S3.CRUISE_ALT_M = 60.0
    return S3.main()


if __name__ == '__main__':
    sys.exit(main())
