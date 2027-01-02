#!/usr/bin/env python3
"""Deriva del paquete con el viento durante la suelta (AS-001, SR-MSN-014-D).

    python3 scripts/package_drift.py

Integra la caída de un paquete de 1 kg con arrastre cuadrático: primero la caja sola y, tras el tiempo de apertura, el paracaídas.
No usa el simulador. La velocidad de descenso (TBD-6), el tiempo de apertura y la caja son SUPUESTOS hasta ensayar la suelta.
"""

import math

G, RHO = 9.81, 1.225
MASS_KG = 1.0
BOX_CDA = 1.0 * 0.15 * 0.15     # caja de 15 cm de lado, m2
DT = 0.002


def fall(height_m, wind_mps, descent_mps, opening_s):
    """(deriva en m, tiempo en s, velocidad vertical al tocar suelo en m/s). El dron está quieto al soltar."""
    chute = 2.0 * MASS_KG * G / (RHO * descent_mps ** 2)     # CdA con el que esa es la velocidad de equilibrio
    t = x = vx = vz = z = 0.0
    while z < height_m:
        cda = BOX_CDA if t < opening_s else chute
        rx, speed = vx - wind_mps, math.hypot(vx - wind_mps, vz)
        k = 0.5 * RHO * cda * speed / MASS_KG
        # implícito en el arrastre: estable con el paracaídas abierto
        vx = (vx + DT * k * wind_mps) / (1.0 + DT * k)
        vz = (vz + DT * G) / (1.0 + DT * k)
        x, z, t = x + vx * DT, z + vz * DT, t + DT
    return x, t, vz


def main():
    print(f'Paquete de {MASS_KG:.0f} kg, dron quieto sobre el centro de la zona. Apertura del paracaídas: 1,0 s')
    print('altura  descenso | deriva con viento de 4, 8 y 11 m/s | fórmula de DOC-06 con 11 m/s')
    for height in (15.0, 20.0, 30.0):
        for descent in (4.0, 6.0, 8.0):
            drift = [fall(height, w, descent, 1.0)[0] for w in (4.0, 8.0, 11.0)]
            print(f'{height:4.0f} m  {descent:4.0f} m/s | ' + '  '.join(f'{d:5.1f} m' for d in drift)
                  + f' | {height / descent * 11.0:5.1f} m')


if __name__ == '__main__':
    main()
