# Gemelo virtual de la célula PGM60

![Portada](docs/portada.png)

Proyecto final de **Automatización Avanzada**. Un robot ABB IRB 1100 (CRB 1100-4/0.58) colgado del techo monta y desmonta una figura de piezas Duplo sobre un palé que circula por una cinta ovalada FlexLink. El repositorio contiene el programa del **robot real** y su **gemelo virtual**, que ejecuta el mismo programa sobre una réplica 3D de la planta.

## ▶️ Pruébalo online

**https://paella-chef.github.io/gemelo-virtual-PGM60/**

Abre el enlace y pulsa **Iniciar**. No hace falta instalar nada: funciona en el navegador del ordenador o del móvil.

- **Velocidad**: ×0,5 a ×8, o *Paso* para ir instrucción a instrucción.
- **Vistas**: Perspectiva, Palé, Surtidor, Frontal y Planta. Con el ratón se gira (arrastrar) y se hace zoom (rueda).
- **Estructura a montar → Cambiar…**: elige una plantilla o diseña tu propia figura. El editor te avisa si una pieza flota, choca con la pinza o queda fuera del alcance del robot.

🎬 **Vídeo:** [`video/Gemelo_virtual_PGM60.mp4`](video/Gemelo_virtual_PGM60.mp4). Compara el robot real con el gemelo en los movimientos clave: coger y sacar una pieza del surtidor, ponerla en el palé, quitarla del palé y el montaje completo.

## ¿Cómo se "lanza" un programa desde GitHub?

GitHub por sí mismo solo **guarda archivos**, no ejecuta programas. Para que el gemelo se pueda usar desde un enlace se combinan dos cosas:

1. **El gemelo es una página web autocontenida.** [`gemelo/gemelo_PGM60.html`](gemelo/gemelo_PGM60.html) es un único archivo HTML que lleva dentro todo lo que necesita:
   - el dibujo 3D (con la librería Three.js);
   - la cinemática del robot;
   - la simulación de la cinta, los topes, el surtidor y la pinza;
   - el programa RAPID traducido a JavaScript, instrucción a instrucción.

   Todo se ejecuta **en el navegador de quien lo abre**. No hay servidor ni nada que instalar.
2. **GitHub Pages publica el repositorio como web.** Pages está activado en *Settings → Pages*, con la rama `main` y la carpeta raíz. GitHub sirve los archivos del repo en `https://paella-chef.github.io/gemelo-virtual-PGM60/`. El [`index.html`](index.html) de la raíz solo redirige a `gemelo/gemelo_PGM60.html`.

Cada vez que se sube un cambio a `main`, la web se actualiza sola en uno o dos minutos.

Otras formas de usarlo:

- **Sin internet**: descarga `gemelo/gemelo_PGM60.html` (botón *Download raw file*) y ábrelo con doble clic.
- **En RobotStudio**: el programa `rapid/MainModule_Gemelo.mod` se ejecuta en el controlador virtual de ABB, siguiendo [`docs/GUIA_RobotStudio.md`](docs/GUIA_RobotStudio.md).
- **En el robot real**: `rapid/MainModule_robot_real.mod` se carga en el controlador del IRB 1100 desde RobotStudio o la FlexPendant. Ese programa es el que mueve el robot físico; GitHub solo lo guarda.

## Qué hace el programa (`MainModule`)

1. **Espera el palé**: lo deja pasar del pre-stop (PSTOP) al STOP y sube el centrador (LOC).
2. **Montaje**: coge cada pieza del surtidor con una salida en L (sube 17 mm y sale 50 mm) y la coloca en el palé siguiendo la figura `FIG` (8 piezas en 4 niveles).
3. **Libera el palé**: el palé da la vuelta a la cinta y vuelve al STOP.
4. **Desmontaje**: de arriba abajo, agarra cada pieza, la gira 10° sobre su arista inferior (herramienta `tPivote`), la levanta y la devuelve al surtidor.
5. Mide los tiempos de montaje y desmontaje y los muestra con `TPWrite`.

## Contenido

| Carpeta | Contenido |
|---|---|
| `rapid/MainModule_robot_real.mod` | Programa del robot real. |
| `rapid/MainModule_Gemelo.mod` | El mismo programa con `SIMULACION := TRUE`: las esperas de los sensores tienen tiempo máximo y hay dos salidas para crear y retirar piezas en el surtidor virtual. |
| `config/` | E/S virtuales (`EIO_Gemelo.cfg`, con *cross-connections* que simulan la cinta) y gravedad para robot colgado (`MOC_robot_colgado.cfg`). |
| `index.html` | Portada de GitHub Pages: redirige al gemelo web. |
| `gemelo/gemelo_PGM60.html` | **Gemelo web 3D.** Online en GitHub Pages o descargado; funciona sin conexión. Ejecuta el programa instrucción a instrucción con puntero de programa, E/S, ejes y FlexPendant. |
| `geometria/` | Planta en STEP y STL (mm, en coordenadas de mundo): estructura, cinta ovalada, palé, topes, centrador y surtidor. |
| `docs/GUIA_RobotStudio.md` | Guía para montar el gemelo en RobotStudio. |
| `src/` | Scripts que generan la geometría (CadQuery) y el gemelo web (Three.js). |
| `video/` | Vídeo final: robot real y gemelo virtual. |

## Cómo está construido el gemelo

- **Robot**: base a Z = 1750 mm girada 180° sobre X; `wobj0` es la base del robot, igual que en el real. Base → mundo: `(x, y, z) → (x, −y, 1750 − z)`.
- **Cinemática** sacada de la estación de RobotStudio: J2 a 327 mm, brazo de 280 mm, antebrazo de 300 mm (con un offset de 10 mm) y muñeca–brida de 64 mm. Las configuraciones de los robtargets reales coinciden con las de la cinemática (`[0,0,-1,1]` en el palé y `[-1,-1,-1,1]` en el surtidor).
- **Palé colocado en `pPale1`**: la placa Duplo queda justo bajo los puntos reales y la rejilla de tetones (16 mm) coincide con `PASO`.
- **Surtidor**: rampa inclinada 55,8° según la orientación de `psurtidor`. La cola de piezas baja por gravedad al sacar una pieza y sube empujada al devolverla.
- **Cinta ovalada**:
  - Rectas paralelas a X, con PSTOP, STOP y centrador.
  - Guías en las rectas y en las curvas.
  - El palé avanza hacia −X en la recta de trabajo.
- **Pinza**: las mordazas cierran en el eje Y de `tPinza60`, por las caras libres de la pieza. Están ajustadas al Duplo 2x2 (31,7 mm).
- **Comprobación**: en el ciclo completo simulado no hay colisiones de la pinza ni de la pieza sujeta con la rampa, las piezas del palé o la cinta.

## Uso rápido

- **Gemelo web**: abre https://paella-chef.github.io/gemelo-virtual-PGM60/ (o `gemelo/gemelo_PGM60.html` descargado) → *Iniciar* (velocidad ×1 a ×8, modo paso a paso, vistas de cámara).
- **Elegir la estructura a montar**: en el gemelo web, *Estructura a montar → Cambiar…*.
  - Plantillas: muro de 8 (FIG original), torre de 2, torre de 5, pirámide, escalera, arco, dos muros paralelos.
  - También puedes diseñar la tuya pieza a pieza por niveles, con color y orden de montaje.
  - El editor comprueba que cada pieza esté apoyada y colocada después de la que la sostiene, que no se solape con otras, que los dedos y el cuerpo de la pinza no choquen y que el robot llegue.
  - *Aplicar y reiniciar* carga la estructura en el programa (se ve en el panel RAPID).
  - *Copiar* da el `CONST num FIG{n,3}` listo para pegar en el programa del robot real.
- **RobotStudio**: sigue `docs/GUIA_RobotStudio.md`:
  1. Colgar el robot.
  2. Cargar los `.cfg`.
  3. Cargar `MainModule_Gemelo.mod`.
  4. Importar los STEP.
  5. Montar el Smart Component de la pinza y el surtidor.

> Las cotas de la estructura, la cinta y el surtidor se han estimado a partir de fotos y vídeos del laboratorio. Las posiciones que usa el robot (`pPale1`, `psurtidor`) son las reales.

---
Ángel · Diciembre 2026
