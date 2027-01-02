# Hito S4 — geovalla, misión y fallos

> El software (`drone_fcu_loader`, `drone_fcu_plan`, `health_monitor` y la conexión de `mission_manager`) vive en el repo `drone-ros`. Aquí
> quedan los casos de contingencia y su arnés.

Objetivo (DOC-10 §8): que PX4 tenga cargadas la geovalla, la misión y sus parámetros antes de armar, comprobados por
relectura (SR-MSN-003), y que responda a los fallos con esa configuración.

## Casos

`scripts/run_s4.sh` lanza cada caso con un PX4 SITL (SIH) limpio. Los dos últimos arrancan todos los nodos con `s4.launch.py`; los
demás cargan el plan con el mismo código que usa el nodo `fcu_loader`:

| Caso | Qué hace | Criterio |
| --- | --- | --- |
| `load` | Carga y relectura; otro cambia un parámetro y la geovalla | Detecta los dos cambios y los corrige al volver a cargar |
| `velocidad` | Otra estación había subido el límite a 18 m/s; se ordenan 20 m/s y luego mando a fondo | La carga lo devuelve al de `ops/` (12 m/s) y el dron no lo pasa (SR-FMS-011-D) |
| `sim08` | Corta todos los enlaces en crucero | Regreso en menos de 19,5 s y no antes de `COM_DL_LOSS_T` |
| `sim09` | Latencia de 400 a 800 ms y pérdida del 30 % en cada sentido | Posición en tierra sin huecos de más de 1 s; no cambia de modo |
| `sim10` | Pérdida de GNSS en crucero | Aterriza o desciende en menos de 10 s (límite de la prueba: TBD-3 sin fijar) |
| `sim12` | Destino fuera de la geovalla y cruce a mano | PX4 rechaza el destino; al cruzar, regreso y vuelta al volumen |
| `sim16b` | Cae el companion y a la vez el enlace de mando | Regreso en menos de 19,5 s |
| `sim17` | Batería crítica en crucero | Regreso o aterrizaje |
| `sim18` | Para un motor en vuelo | Solo registra el resultado (ADR-005: sin criterio de paso) |
| `mision` | Misión completa con suelta real; `fcu_loader` carga PX4 sin ayuda del script | No se puede iniciar hasta verificar la carga; termina sin avisos de nodos |
| `sim16a` | Mata `mission_manager` en crucero, con el enlace de mando activo | `health_monitor` ordena el regreso: PX4 regresa en menos de 5 s (límite de la prueba), aviso al piloto y latido cortado |

Los 19,5 s son 2,5 s de detección + `COM_DL_LOSS_T` (10 s) + `COM_FAIL_ACT_T` (5 s) + 2 s de margen.

```bash
source env_native.sh
./scripts/run_s4.sh                # todos, unos 16 min
./scripts/run_s4.sh sim08 sim12    # solo estos
```

Los logs y `summary.txt` quedan en `logs/s4_<fecha>/`.

## Límites conocidos

- Salvo `mision` y `sim16a`, los casos prueban PX4 y la carga **sin nodos de ROS 2**: las órdenes de vuelo las envía el script.
- Al cruzar la geovalla a mano, el dron la rebasa unos 25 m antes de volver. El margen entre la geovalla y lo que protege
  tiene que cubrirlo. Se verificará en vuelo real.
- `start_sim.sh` y `run_s4.sh` bajan el arrastre del simulador (`SIH_KDV` a 0,3): con el de serie el dron no pasa de unos 10 m/s y
  no llegaría a los 12 m/s de crucero. El valor es una suposición, no una medida del dron real.
- El límite de velocidad no actúa en Altitud ni Estabilizado, donde el piloto manda la inclinación y no la velocidad.
- `NAV_DLL_ACT=2` hace que PX4 no arme sin una estación de tierra conectada.
- Los escenarios S3 siguen cargando los `DG_*` desde su script y arrancan `mission_manager` con `require_fcu_load:=false` y, desde S5, `require_fts:=false`.
- Si caen a la vez `mission_manager` y `health_monitor` y sigue el enlace de mando, el dron se queda en Hold hasta que el piloto
  ordene el regreso o actúe la protección de batería.
