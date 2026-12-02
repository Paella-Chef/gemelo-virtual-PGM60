# Gemelo virtual de la célula PGM60 — montaje en RobotStudio

Todo está en `C:\MiRobotStudio\Proy\PGM60_1\GemeloVirtual`. Tiempo estimado: 20–30 min.

| Carpeta / archivo | Qué es |
|---|---|
| `gemelo_PGM60.html` | Gemelo 3D en el navegador que ya ejecuta el ciclo completo (montar → vuelta del palé → desmontar). Ábrelo con doble clic; funciona sin conexión. |
| `geometria/STEP/*.step` | Planta en piezas, **ya colocada en coordenadas de mundo (mm)**: no hay que mover nada al importar. |
| `geometria/Planta_completa.step` | Toda la planta en un solo archivo, con colores. |
| `geometria/STL/*.stl` | Lo mismo en STL (mm), por si STEP diera problemas. |
| `RAPID/MainModule_Gemelo.mod` | Tu programa (`proyecto final.txt`) adaptado a simulación. |
| `Config/EIO_Gemelo.cfg` | Señales del programa + 2 *cross-connections* que simulan los sensores de la cinta. |
| `Config/MOC_robot_colgado.cfg` | Gravedad para robot colgado (gravity beta = π). |
| `referencia_videos/` | Fotogramas de tus vídeos usados como referencia. |

Los módulos y `.cfg` también están copiados en el HOME del controlador virtual (`HOME/GemeloVirtual`), así los encuentras directamente al cargar desde RobotStudio.

## Cómo está construida la planta

- Suelo en Z = 0. La base del robot está a **Z = 1750 mm**, girada 180° sobre X (colgada).
- `wobj0` = sistema base del robot, igual que en el robot real (Z hacia abajo, por eso tu `sZ := -1`). Base → mundo: `(x, y, z) → (x, −y, 1750 − z)`.
- **Palé colocado en tus puntos**: la placa Duplo queda justo bajo `pPale1` (centro del palé en mundo X = 126.8, Y = −333.7; cara superior Z = 963.9 con el centrador arriba). La primera pieza de `FIG` cae exactamente en `pPale1` y la rejilla de tetones (16 mm) coincide con `PASO`.
- **Surtidor**: rampa inclinada 55,8° alineada con la orientación de `psurtidor`, con un labio inferior de 12 mm (la pieza se levanta 17 mm y sale 50 mm en L, como en tu código).
- **Cinta ovalada** tipo FlexLink, con las rectas paralelas al eje X del mundo y el óvalo orientado como en el laboratorio (girado 180° alrededor del centro del palé):
  - Recta de trabajo en Y = −333.7 (pasa por el centro del palé). El palé avanza hacia **−X**.
  - PSTOP en X = 376.8 (250 mm antes del STOP) y STOP con el centrador LOC en X = 126.8.
  - Recta de retorno en Y = 66.3, del lado del robot y del surtidor.
  - Dos curvas de R = 200 mm (centros en X = 603.7 y X = −246.3), con sus discos negros y **guías interior y exterior también en las curvas**.
  - Estructura ensanchada en X (de −700 a 980) para que la cinta quepa sin tocar los postes.
- **Surtidor**: la cola de piezas de la rampa se desliza:
  - Baja por gravedad cuando el robot saca la de abajo con la salida en L.
  - Sube empujada cuando el robot devuelve una pieza por el mismo camino.
  - Esto solo está animado en el gemelo web; en RobotStudio lo hacen el `Source` y el `Sink` del paso 6.
- **Pinza**: las mordazas cierran a lo largo del eje **Y de `tPinza60`**. Así agarran la pieza por las caras libres: en el palé, las piezas vecinas de la figura están a 0,3 mm en el eje X de la herramienta, y en la rampa allí están el labio y la pieza siguiente. Cerradas, las mordazas tocan justo las caras del Duplo (31,7 mm) y abiertas se separan 8 mm por lado. Agarran los 11 mm superiores del cuerpo de la pieza y quedan por encima de los carriles de la rampa.
- Las cotas de estructura, cinta y surtidor se han estimado a partir de las fotos y vídeos; lo que se ha medido de verdad son tus puntos `pPale1` y `psurtidor`, y el resto se ha colocado en torno a ellos.
- Comprobado con la cinemática del CRB/IRB 1100-4/0.58 (sacada de tu estación): todos los puntos del ciclo son alcanzables y las configuraciones coinciden con las de tus robtargets (`[0,0,-1,1]` en el palé, `[-1,-1,-1,1]` en el surtidor).

## 0. Copia de seguridad

Archivo → Guardar como… → `PGM60_gemelo`. Así la estación original queda intacta.

## 1. Colgar el robot

1. En *Diseño*, clic derecho en `CRB1100_4_58__01` → **Posición → Establecer posición**.
2. Posición X 0, Y 0, **Z 1750**; Orientación **RX 180**, RY 0, RZ 0 → Aplicar.
3. Cuando pregunte si quieres mover también el sistema de coordenadas de la tarea (*task frame*): **Sí**. Así `wobj0` sigue pegado a la base del robot, como en el real.

## 2. Gravedad del robot colgado

1. Pestaña *Controlador* → Configuración → **Cargar parámetros** → marca *Cargar parámetros y reemplazar duplicados* → `HOME/GemeloVirtual/MOC_robot_colgado.cfg`.
2. Si no lo acepta: Configuración → *Motion* → *Robot* → `ROB_1` → **Gravity Beta = 3.141593**.
3. Reinicia el controlador cuando lo pida.

## 3. Señales de E/S

1. Controlador → Configuración → Cargar parámetros → *Cargar parámetros si no hay duplicados* → `HOME/GemeloVirtual/EIO_Gemelo.cfg`.
2. Reinicia el controlador.

Se crean `O_ROBOT2_P1/P2`, `O_S2_PSTOP_ON/OFF`, `O_S2_STOP_ON/OFF`, `O_S2_LOC_UP/DOWN`, `I_S2_PSTOP`, `I_S2_STOP` y dos salidas solo de simulación: `doSimNuevaPieza` y `doSimRecogerPieza`.

Las *cross-connections* hacen de PLC de la cinta: `I_S2_PSTOP` sigue a `O_S2_PSTOP_ON` e `I_S2_STOP` sigue a `O_S2_STOP_ON`, así `EsperarPale` no se queda bloqueado. Si más adelante modelas los sensores con Smart Components, carga `EIO_Gemelo_sin_cross.cfg` en su lugar.

## 4. Programa

1. Pestaña *RAPID* → tarea `T_ROB1`: **borra o descarga `Module1`**, porque tiene otro `main` y otra `tPivote` y chocarían con tu programa.
2. Clic derecho en `T_ROB1` → **Cargar módulo** → `HOME/GemeloVirtual/MainModule_Gemelo.mod` → Aplicar.
3. RAPID → **Sincronizar con la estación**, para ver `pPale0`, `pPale1` y `psurtidor` en 3D.

Diferencias con tu `proyecto final.txt` (todo controlado por `CONST bool SIMULACION := TRUE`):

- `WaitDI I_S2_PSTOP/I_S2_STOP` → `EsperarDI`, que en simulación espera como máximo 10 s y avisa por la FlexPendant.
- `PulseDO doSimNuevaPieza` al final de `Inicializar` y después de sacar cada pieza en `CogerSurtidor`; `PulseDO doSimRecogerPieza` después de soltar en `DejarSurtidor`.
- Las posiciones, la figura `FIG` y todos los movimientos no cambian.

## 5. Importar la planta

1. *Inicio* → **Importar geometría** → selecciona a la vez estos archivos de `geometria/STEP`: `Estructura`, `Cinta_FlexLink`, `Pale_base`, `Pale_placa_Duplo`, `Tope_PSTOP_dedo`, `Tope_STOP_dedo`, `Centrador_LOC`, `Surtidor`, `Piezas_en_surtidor`. Si pregunta unidades: **mm**.
2. Colores sugeridos (clic derecho → Modificar → Gráficos/Color): estructura y cinta gris aluminio, placa del palé amarillo, topes negros.
3. **Orientación de la pinza `PGM60` de tu estación**: pon el robot en `psurtidor` y comprueba que las mordazas cierran perpendiculares a la rampa, sobre las caras laterales de la pieza y no hacia el labio ni hacia la pieza siguiente. Si cierran en la otra dirección:
   - Desconecta la herramienta.
   - Gírala 90° sobre su eje Z.
   - Vuelve a conectarla a la brida.

   El programa usa su propia `tPinza60`, así que esto solo cambia el modelo visual, no las trayectorias.
4. Opcional: importa `Referencia_figura_montada.step` para ver dónde debe quedar la figura terminada. Ocúltala después de comprobarla.
5. Mueve la pieza `LegoDuplo2x2` que ya tenías (estaba a 3 mm del suelo bajo el robot) a un lado, o bórrala.

Comprobación rápida: en *Trayectorias y objetivos* → clic derecho en `pPale1` → **Ver robot en el objetivo**. La pinza tiene que quedar sobre el palé, en la primera pieza de la figura de referencia. Repite con `psurtidor`: la pinza queda sobre la pieza inferior de la rampa.

## 6. Pinza y surtidor con un Smart Component

*Modelado* → **Componente inteligente** → nómbralo `SC_Pinza`. Antes, pon el robot en `psurtidor` (*Ver robot en el objetivo*), porque las coordenadas siguientes son para esa postura.

Componentes que hay que añadir:

| Componente | Propiedades |
|---|---|
| `LineSensor` | Start = (487.2, 246.6, 1117.5), End = (505.4, 246.7, 1105.1), Radius = 3. Atraviesa el cuerpo de la pieza entre los dedos. |
| `Attacher` | Parent = `PGM60` (la pinza) |
| `Detacher` | — |
| `Source` | Source = `Pieza_Duplo_2x2_origen` (impórtala desde `geometria/STEP` y ocúltala). Position = (508.07, 246.67, 1103.34). Orientation RX 0.12, RY −55.85, RZ 0. **Transient = True**. |
| `Sink` | — |

Enlaces de propiedades:

- `LineSensor.SensedPart` → `Attacher.Child`
- `Attacher.Child` → `Detacher.Child`
- `Attacher.Child` → `Sink.Object`

Señales del componente (entradas digitales): `diCerrar`, `diAbrir`, `diNueva`, `diRecoger`. Conexiones de E/S:

- `diCerrar` → `LineSensor.Active`
- `LineSensor.SensorOut` → `Attacher.Execute`
- `diAbrir` → `Detacher.Execute`
- `diNueva` → `Source.Execute`
- `diRecoger` → `Sink.Execute`

Después:

1. Clic derecho en `LineSensor` → **Conectar a** → `PGM60` (mantener posición: Sí), para que el sensor viaje con la pinza.
2. Clic derecho en la pinza `PGM60` → desmarca **Detectable**, para que el sensor no se detecte a sí mismo.
3. *Simulación* → **Lógica de la estación** → conecta las salidas del controlador con las entradas de `SC_Pinza`:

| Controlador | SC_Pinza |
|---|---|
| `O_ROBOT2_P2` (cerrar) | `diCerrar` |
| `O_ROBOT2_P1` (abrir) | `diAbrir` |
| `doSimNuevaPieza` | `diNueva` |
| `doSimRecogerPieza` | `diRecoger` |

4. Borra la entrada antigua del *Gestor de eventos* que enganchaba `LegoDuplo2x2` con `oPinza`, para que no interfiera.

Resultado: `Inicializar` crea la primera pieza en la rampa, `CogerSurtidor` la coge y repone otra al salir, las piezas soltadas en el palé se quedan allí, y en el desmontaje el sensor vuelve a cogerlas. Al devolver cada pieza, `doSimRecogerPieza` la "mete" en el almacén con el `Sink`.

## 7. Simular

*Simulación* → Configuración: tarea `T_ROB1`, punto de entrada `main` → **Reproducir**. En la FlexPendant verás `Montaje (s)` y `Desmontaje (s)`. En el gemelo web salen unos 80 s y 73 s, sin contar el recorrido del palé.

El palé queda fijo en el STOP; la vuelta por la cinta la "hacen" las *cross-connections*. Si quieres verlo moverse, añade un `LinearMover`/`PoseMover` en `Pale_base` + `Pale_placa_Duplo`, en dirección −X y gobernado por `O_S2_STOP_OFF`. Los topes y el centrador son piezas separadas para poder animarlos igual.

## Para volver al robot real

Usa tu `proyecto final.txt` original, o pon `SIMULACION := FALSE` en `MainModule_Gemelo.mod`. Las instrucciones extra no hacen nada en ese caso, pero las señales `doSim*` tendrían que existir en el controlador real.

## Nota sobre pPale0

`pPale0` está declarado pero el programa no lo usa: `PosPale` calcula todas las piezas desde `pPale1`. Las dos posiciones están a menos de 1 mm entre sí; solo cambia la orientación de la pinza (60°).
