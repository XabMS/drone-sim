# Hito S5 — corte de motores independiente (FTS)

> El software (`drone_fts`, y lo que lo usa en `mission_manager`, `health_monitor` y `pilot_confirm_bridge`) vive en el repo
> `drone-ros`. Aquí quedan los casos y lo que rodea al FTS en la simulación.

El FTS corta la alimentación de los motores por orden del piloto o cuando su propio GNSS lo sitúa fuera del volumen de contingencia. En
el dron será otro equipo, con batería, GNSS, radio y microcontrolador propios (ADR-002). En la simulación es `fts_sim`, un proceso que
ejecuta el mismo código que irá al microcontrolador y que no conoce PX4 ni ROS 2.

## Cómo encaja en la simulación

| Interfaz | En el dron | En la simulación (`tests/fts_world.py`) |
| --- | --- | --- |
| GNSS del FTS | Receptor propio | Posición verdadera del simulador más ruido, a 10 Hz. No pasa por la estimación de PX4 |
| I-09, orden del piloto | ExpressLRS 868 MHz, tramas CRSF | Las mismas tramas CRSF, a 50 Hz |
| I-07, corte | MOSFET en la línea de los ESC | Pone a cero el empuje y el par máximos de SIH. PX4 no se entera, igual que si los motores se quedaran sin alimentación |
| I-08, estado | UART aislada, solo del FTS al companion | Un pseudoterminal que `fts_monitor` abre como si fuera la UART |

## Secuencia de prevuelo del piloto

1. Con el interruptor de armado (A) en reposo, mantener el pulsador de terminación (B) más de 0,5 s: es la prueba, no corta.
2. Soltar B y pasar A a activo. El FTS solo se arma con la prueba hecha, GNSS y batería buenos y dentro del volumen.
3. `mission_manager` deja iniciar cuando el FTS está armado, sano, con enlace y con el mismo volumen de contingencia que la misión.

En vuelo, mantener B más de 0,5 s con A activo corta los motores. El corte queda enclavado hasta apagar el FTS.

## Casos

| Caso | Qué hace | Criterio |
| --- | --- | --- |
| `sim11` | El GNSS de PX4 deriva hasta 4 m/s sin que PX4 lo note | El FTS corta al salir del volumen, con PX4 todavía en Hold |
| `sim13` | Geovalla de PX4 desactivada y dron a 12 m/s hacia fuera | Corta tras 5 posiciones fuera del volumen |
| `sim14` | El piloto ordena la terminación en crucero | Corta a los 0,5 s de pulsar |
| `sim15` | Pulsaciones cortas, ruido, tramas corruptas, órdenes sueltas, pérdida de enlace y de GNSS, saltos de posición | Ninguna corta; con las dos condiciones válidas, sí |
| `fts_mision` | Sin FTS, sin armar y con el volumen de otra operación; después, misión completa | No deja iniciar hasta que todo es correcto; el FTS no actúa |
| `fts_fallo` | El FTS se queda sin alimentación en crucero | Los motores siguen y el dron regresa en menos de 5 s (ADR-004) |
| `fts_corte` | Corte del piloto con todos los nodos | La misión deja de mandar y tierra recibe la causa |

En los cuatro primeros se mide además la reacción del FTS (SR-FTS-001): de la entrada que completa la condición a la orden de corte.

```bash
source env_native.sh
./scripts/run_s5.sh                    # todos, unos 10 min
./scripts/run_s5.sh sim13 fts_fallo    # solo estos
```

Los logs y `summary.txt` quedan en `logs/s5_<fecha>/`.

Para volar a mano con el FTS hacen falta `fts_sim` y su mundo: `ros2 run drone_fts drone_fts_config OPS_DIR CIUDAD volumen.bin` genera el
volumen, y `tests/fts_world.py` muestra cómo alimentarlo.

## Límites conocidos

- Se prueba la lógica, no el equipo: la reacción medida no incluye el optoacoplador, el MOSFET ni la parada de las hélices. Se medirá en banco.
- El GNSS llega ya decodificado. El protocolo del receptor se programará cuando se elija el modelo.
- La independencia es de procesos y de datos. La de alimentación, montaje y radio se demuestra con el hardware (CCA).
- Un engaño del GNSS (spoofing) afectaría a la vez a PX4 y al FTS (DOC-15, TH-09). En `sim11` solo se engaña a PX4.
- El volumen de contingencia de las pruebas está a 40 m del operacional, para no volar minutos hasta él; el de `ops/`, a 556 m.
