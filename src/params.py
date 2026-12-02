"""Parámetros de la planta (mm). Mundo: Z arriba, suelo Z=0.
La base del robot está colgada en (0,0,H) girada 180º sobre X, de modo que
base -> mundo:  (x, y, z) -> (x, -y, H - z).  wobj0 = sistema base."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from kin import rt, RelTool, Offs

H = 1750.0                      # altura de la base del robot (cara de montaje)
RX180 = R.from_euler('x', 180, degrees=True)

def b2w(p):
    p = np.asarray(p, float)
    return np.array([p[0], -p[1], H - p[2]])

def b2w_rot(r):
    return RX180 * r

# ---- puntos del programa real (base) ----
tPinza60 = rt([0, 0, 0], [0.866025, 0, 0, 0.5])
pPale1 = rt([126.83, 317.70, 698.93], [0.715896, 0.000372444, 0.000170771, 0.698207])
psurt = rt([435.90, -246.48, 597.71], [0.883548, 0.000950068, 0.468339, -0.000503999])

PASO, HPIEZA = 16.0, 19.2
LADO = 31.7                     # Duplo 2x2
L_PINZA = 87.2                  # brida -> cara inferior de la pieza (68 + 19.2)

# ---- palé ----
PALE_W = 160.0
PALE_H_BASE, PALE_H_TOP = 50.0, 20.0
PALE_H = PALE_H_BASE + PALE_H_TOP
LOC_LIFT = 5.0                  # el centrador eleva el palé 5 mm
pale_top_base_z = pPale1.p[2] + L_PINZA               # en base
PALE_TOP_W = H - pale_top_base_z                       # 963.87 en mundo
ZC = PALE_TOP_W - PALE_H - LOC_LIFT                    # cara superior cadena
PALE_C = np.array([pPale1.p[0], -(pPale1.p[1] + PASO)])  # centro palé en mundo (x,y) en el STOP

# ---- cinta ovalada (rectas paralelas al eje X del mundo) ----
# Óvalo girado 180° alrededor del centro del palé: el retorno pasa por el lado
# del robot y el palé avanza hacia -X en la recta de trabajo.
Y_W = PALE_C[1]                 # recta de trabajo (pasa por el centro del palé)
Y_R = Y_W + 400.0               # recta de retorno
R_CURVA = abs(Y_W - Y_R) / 2
Y_M = (Y_W + Y_R) / 2
D = -1.0                        # sentido de avance en la recta de trabajo (+1: +X, -1: -X)
X_E2 = PALE_C[0] + 476.83       # centro de la curva de entrada (aguas arriba)
X_E1 = PALE_C[0] - 373.17       # centro de la curva de salida (aguas abajo)
TRACK_W, TRACK_H = 90.0, 60.0
V_CINTA = 180.0                 # mm/s
X_STOP = PALE_C[0]
X_PSTOP = X_STOP - D * 250.0    # centro del palé en el pre-stop
S_OUT = 1.0 if Y_W > Y_R else -1.0   # lado exterior de la recta de trabajo
G_RAIL = 86.0                   # distancia del eje de la cinta a las guías

# ---- estructura ----
FR_X = (-700.0, 980.0)
FR_Y = (-1050.0, 650.0)
PROF = 45.0
FR_TOP = H + 15 + PROF          # 1810

# ---- surtidor ----
SURT_ROT_B = psurt.r
SURT_N = 6                      # piezas en cola

def surt_tool_to_world(v):
    """punto en el sistema herramienta de psurtidor -> mundo"""
    pb = psurt.p + psurt.r.apply(v)
    return b2w(pb)

SURT_ROT_W = b2w_rot(psurt.r)


def brick_poses_pale(FIG):
    """centro de la cara inferior de cada pieza (mundo) y rotación"""
    out = []
    for f in FIG:
        p = Offs(pPale1, f[1] * PASO, f[0] * PASO, -f[2] * HPIEZA)
        c = p.p + p.r.apply([0, 0, L_PINZA])
        out.append(b2w(c))
    return out


if __name__ == '__main__':
    print('pale top W', PALE_TOP_W, 'ZC', ZC, 'pale centre', PALE_C)
    print('surt brick bottom', surt_tool_to_world([0, 0, L_PINZA]))
    print('surt rot world euler', SURT_ROT_W.as_euler('xyz', degrees=True))
