# Hito S6 — viento y energía

> El cálculo de energía y de viento (`drone_core/energy.hpp`) y lo que lo usa en `mission_manager` viven en `drone-ros`. El viento, el
> arrastre y el consumo simulados, en el simulador SIH de `drone-px4`. Aquí quedan el vehículo, los casos y las cuentas de deriva.

**Qué vale y qué no.** Los casos prueban que el sistema reacciona bien: calcula la energía, no sale si no llega y regresa a tiempo. El
alcance que sale de ellos depende de parámetros **supuestos**: no demuestra el del dron real.

## De dónde sale cada parámetro

| Parámetro | Valor | Origen |
| --- | --- | --- |
| Masa | 2,0 kg en vacío y 1,0 kg de carga | Estimación de DOC-08 §4 |
| Batería | 74 Wh | 4S 5000 mAh nominales |
| Área de las hélices | 0,2027 m² | Geometría: cuatro de 10 pulgadas |
| Rendimiento global (hélice, motor y ESC) | 0,45 | Ajustado: con él, los 18 min de Holybro en estacionario sin carga salen gastando 61 de los 74 Wh |
| Arrastre | 0,3 N por m/s, más 0,03 m² | **Supuesto.** A 12 m/s son unos 6 N |
| Aviónica, companion y radio | 15 W | **Supuesto** |
| Empuje máximo por motor | 12,5 N | Banco de un motor parecido (SunnySky X2216) a los 20 A que admite el ESC |
| Subida y bajada medias | 1,9 y 1,2 m/s | Medidas en la simulación |

El vehículo está en `scripts/vehicle_x500.sh`. Sus valores de energía tienen que coincidir con `energy.*` de
`drone_mission/config/mission_manager.yaml`. Se recalibran en el banco de empuje y en el primer vuelo.

El mismo modelo calcula la previsión en `drone-ros` y el consumo en el simulador. Que coincidan (caso `sim03p` y otros) comprueba el perfil
de vuelo, no las constantes: si el rendimiento real es peor, los dos se equivocan igual.

## Casos

| Caso | Qué hace | Criterio |
| --- | --- | --- |
| `sim01` | 1.200 m sin viento | Entrega, aterriza con el 20 % o más y gasta lo previsto con un 10 % de diferencia como mucho |
| `sim02` | 5 km (AR-003) | No deja iniciar: este dron no llega |
| `sim03` | 1.000 m con 8 m/s y ráfagas de 11 m/s en la peor dirección | Como `sim01`, y además desvío de la ruta < 5 m y de la zona < 3 m |
| `sim03x` | Igual, con viento de costado | Igual |
| `sim03p` | 1.500 m con ese viento y batería 4S de 8.000 mAh | Igual |
| `sim03b` | 1.500 m con ese viento y batería de 5.000 mAh | No deja iniciar |
| `sim04` | Previsión fuera de límites; después, viento que sube en crucero | No inicia; regresa |
| `energia` | La batería cae de golpe en crucero | Regresa y aterriza con la reserva |

```bash
source env_native.sh
./scripts/run_s6.sh                    # todos, unos 35 min
./scripts/run_s6.sh sim03p sim04       # solo estos
```

Los logs y `summary.txt` quedan en `logs/s6_<fecha>/`. Los casos vuelan sin el FTS, que tiene los suyos (`run_s5.sh`).

## Antes de iniciar: batería y previsión de viento

`mission_manager` supone la batería de su yaml y, sin previsión, el viento máximo de AR-004 en la peor dirección. En tierra se cambian así:

```bash
ros2 param set /mission_manager energy.battery_wh 118.4
ros2 param set /mission_manager energy.empty_mass_kg 2.23
ros2 param set /mission_manager wind.forecast_mps 4.0
ros2 param set /mission_manager wind.forecast_gust_mps 6.0
```

La misión se acepta solo si la batería alcanza para volver **con** la carga, por si no se suelta, y conservar el 20 %, más 25 s de
maniobra (`energy.return_margin_s`): detectar la falta de batería, frenar, dar la vuelta y desarmar.

## Deriva del paquete

`python3 scripts/package_drift.py` calcula cuánto arrastra el viento al paquete durante la caída. Con suelta a 20 m, descenso de 4 m/s y
8 m/s de viento son 28 m: cae fuera de la zona de suelta de 10 m de radio aunque se abra en su centro. Los números del paracaídas son
supuestos.

## Límites conocidos

- El viento del simulador es horizontal, constante y con ráfagas periódicas. No hay turbulencia ni efecto de edificios.
- La tensión no cae con la carga ni con el frío: se descuenta energía de un total fijo.
- La estimación de viento de PX4 depende del arrastre supuesto (`EKF2_MCOEF`, `EKF2_BCOEF_*`). En el dron hay que calibrarla volando.
  Después de soltar la carga exagera el viento; no importa, porque ya está regresando.
- PX4 vuelve a 30 m sobre el hub (`RTL_RETURN_ALT`), no a la altura de crucero. El modelo lo tiene en cuenta; los obstáculos de la ruta, no.
