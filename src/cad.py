import os, json
import numpy as np
import cadquery as cq
from params import *

OUT = '/home/claude/gemelo/out/geometria'
os.makedirs(OUT, exist_ok=True)


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def cyl(x, y, z0, z1, r):
    return cq.Workplane().circle(r).extrude(z1 - z0).translate((x, y, z0))


def union(parts):
    w = parts[0]
    for p in parts[1:]:
        w = w.union(p, clean=False)
    return w


def transform(wp, rot, trans):
    rv = rot.as_rotvec()
    ang = np.linalg.norm(rv)
    axis = rv / ang if ang > 1e-12 else np.array([0, 0, 1.0])
    loc = cq.Location(cq.Vector(*map(float, trans)), cq.Vector(*map(float, axis)), float(np.degrees(ang)))
    return cq.Workplane().add(wp.val().moved(loc))


# ------------------------------------------------------------------ estructura
def estructura():
    P = PROF
    parts = []
    for x in FR_X:
        for y in FR_Y:
            parts.append(box(x - P / 2, x + P / 2, y - P / 2, y + P / 2, 0, FR_TOP))
    zt0 = FR_TOP - P
    for y in FR_Y:      # largueros X
        parts.append(box(FR_X[0], FR_X[1], y - P / 2, y + P / 2, zt0, FR_TOP))
    for x in FR_X:      # largueros Y
        parts.append(box(x - P / 2, x + P / 2, FR_Y[0], FR_Y[1], zt0, FR_TOP))
    # travesaños que sujetan el robot
    for y in (-110.0, 110.0):
        parts.append(box(FR_X[0], FR_X[1], y - P / 2, y + P / 2, zt0, FR_TOP))
    # placa de montaje del robot
    parts.append(box(-130, 130, -150, 150, H, H + 15))
    # largueros intermedios a 450 mm
    for y in FR_Y:
        parts.append(box(FR_X[0], FR_X[1], y - P / 2, y + P / 2, 420, 420 + P))
    for x in FR_X:
        parts.append(box(x - P / 2, x + P / 2, FR_Y[0], FR_Y[1], 420, 420 + P))
    # diagonales (como en el laboratorio) en el lado X-
    x = FR_X[0]
    for (ya, yb) in ((FR_Y[0], FR_Y[0] + 700), (FR_Y[1], FR_Y[1] - 700)):
        a = np.array([x, ya, 1050.0]); b = np.array([x, yb, zt0])
        d = b - a; L = np.linalg.norm(d)
        bar = cq.Workplane().box(P, P, L).translate((0, 0, 0))
        ang = np.degrees(np.arctan2(d[1], d[2]))
        bar = bar.rotate((0, 0, 0), (1, 0, 0), -ang).translate(tuple((a + b) / 2))
        parts.append(bar)
    return union(parts)


# ------------------------------------------------------------------ cinta
def cinta():
    parts = []
    hw = TRACK_W / 2
    zc0 = ZC - TRACK_H
    for y in (Y_W, Y_R):
        parts.append(box(X_E2, X_E1, y - hw, y + hw, zc0, ZC))
    for xc, sgn in ((X_E1, D), (X_E2, -D)):
        half = box(xc, xc + sgn * 600, Y_M - 600, Y_M + 600, zc0 - 5, ZC + 30)
        ring = cyl(xc, Y_M, zc0, ZC, R_CURVA + hw).cut(cyl(xc, Y_M, zc0 - 1, ZC + 1, R_CURVA - hw))
        parts.append(ring.intersect(half))
        # disco negro (rueda de curva)
        parts.append(cyl(xc, Y_M, ZC - 25, ZC - 10, R_CURVA - hw - 15))
        # guías de la curva (exterior e interior)
        for r in (R_CURVA + G_RAIL, R_CURVA - G_RAIL):
            rail = cyl(xc, Y_M, ZC - 10, ZC + 22, r + 4).cut(cyl(xc, Y_M, ZC - 11, ZC + 23, r - 4))
            parts.append(rail.intersect(half))
    # guías laterales de las rectas
    for y in (Y_W, Y_R):
        for sg in (-1, 1):
            parts.append(box(X_E2, X_E1, y + sg * G_RAIL - 4, y + sg * G_RAIL + 4, ZC - 10, ZC + 22))
    # patas
    for y in (Y_W, Y_R):
        for x in (X_E1, (X_E1 + X_E2) / 2, X_E2):
            parts.append(box(x - 30, x + 30, y - 30, y + 30, 0, zc0))
            parts.append(box(x - 50, x + 50, y - 50, y + 50, 0, 8))
    # cuerpos de los topes (lado exterior) y del centrador (fijos)
    for xx in (X_STOP + D * (PALE_W / 2 + 15), X_PSTOP + D * (PALE_W / 2 + 15)):
        parts.append(box(xx - 25, xx + 25, Y_W + S_OUT * hw, Y_W + S_OUT * (hw + 40), zc0 - 40, ZC - 5))
    parts.append(box(X_STOP - 60, X_STOP + 60, Y_W - 60, Y_W + 60, zc0 - 70, zc0))
    return union(parts)


def dedo_tope(x_pale):
    """dedo del tope en posición CERRADA (arriba). x_pale = centro del palé detenido"""
    xx = x_pale + D * (PALE_W / 2 + 12)
    return box(xx - 10, xx + 10, Y_W - 15, Y_W + 15, ZC - 40, ZC + 15)


def centrador():
    """centrador/elevador LOC en posición ARRIBA (palé elevado LOC_LIFT)"""
    parts = []
    parts.append(box(X_STOP - 50, X_STOP + 50, Y_W - 50, Y_W + 50, ZC - TRACK_H + 5, ZC - 12))
    for dx, dy in ((-55, -55), (55, 55)):
        parts.append(cyl(X_STOP + dx, Y_W + dy, ZC - 20, ZC + LOC_LIFT + 6, 5))
    return union(parts)


# ------------------------------------------------------------------ palé
def octo(w, c, z0, z1):
    h = w / 2
    pts = [(-h + c, -h), (h - c, -h), (h, -h + c), (h, h - c), (h - c, h), (-h + c, h), (-h, h - c), (-h, -h + c)]
    return cq.Workplane().polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


def pale(base_only=False, top_only=False):
    """palé en origen: centro en XY=0, cara inferior Z=0, cara superior Z=PALE_H"""
    base = octo(PALE_W, 22, 0, PALE_H_BASE)
    top = octo(PALE_W, 30, PALE_H_BASE, PALE_H)
    studs = []
    for i in range(10):
        for j in range(10):
            x = -72 + 16 * i; y = -72 + 16 * j
            if abs(x) + abs(y) < PALE_W - 30 - 10 and max(abs(x), abs(y)) <= 72:
                studs.append(cyl(x, y, PALE_H, PALE_H + 4.5, 4.7))
    top = union([top] + studs)
    if base_only:
        return base
    if top_only:
        return top
    return base.union(top)


# ------------------------------------------------------------------ piezas
def duplo():
    """Duplo 2x2: centro de la cara inferior en origen, tetones hacia +Z"""
    b = box(-LADO / 2, LADO / 2, -LADO / 2, LADO / 2, 0, HPIEZA)
    st = [cyl(x, y, HPIEZA, HPIEZA + 4.6, 4.7) for x in (-8, 8) for y in (-8, 8)]
    return union([b] + st)


# ------------------------------------------------------------------ surtidor
def surtidor():
    """Rampa inclinada (sistema herramienta de psurtidor) + soporte vertical"""
    L = L_PINZA
    loc = []
    loc.append(box(-28, 240, -30, 30, L, L + 10))              # cama
    for s in (-1, 1):                                          # carriles laterales
        loc.append(box(-28, 240, s * (LADO / 2 + 1.0), s * (LADO / 2 + 7.0), L - 7, L))  # carriles: no pisan la pieza
    loc.append(box(-28, -18.5, -15, 15, L - 12, L))            # labio inferior (tope)
    loc.append(box(232, 240, -30, 30, L - 40, L))              # tapa superior
    chute = transform(union(loc), psurt.r, psurt.p)            # en base
    chute = transform(chute, RX180, [0, 0, H])                 # a mundo
    # soporte: pilar bajo el punto medio de la cama
    under = surt_tool_to_world([100, 0, L + 10])
    pil = box(under[0] - 20, under[0] + 20, under[1] - 20, under[1] + 20, 0, under[2] + 5)
    pie = box(under[0] - 120, under[0] + 120, under[1] - 120, under[1] + 120, 0, 10)
    return chute.union(pil).union(pie)


def surt_brick_pose(k):
    """pose (mundo) de la pieza k de la cola (k=0 la que coge el robot)"""
    from scipy.spatial.transform import Rotation as R
    c = surt_tool_to_world([k * (LADO + 0.8), 0, L_PINZA])
    # pieza: +Z local = tetones = -Z herramienta
    rot = SURT_ROT_W * R.from_euler('x', 180, degrees=True)
    return rot, c


if __name__ == '__main__':
    from scipy.spatial.transform import Rotation as R
    FIG = [[0, 0, 0], [2, 0, 0], [1, 0, 1], [-1, 0, 1], [3, 0, 1], [0, 0, 2], [2, 0, 2], [1, 0, 3]]
    comps = {}
    comps['Estructura'] = (estructura(), (0.78, 0.80, 0.82))
    comps['Cinta_FlexLink'] = (cinta(), (0.62, 0.64, 0.66))
    comps['Tope_PSTOP_dedo'] = (dedo_tope(X_PSTOP), (0.15, 0.15, 0.15))
    comps['Tope_STOP_dedo'] = (dedo_tope(X_STOP), (0.15, 0.15, 0.15))
    comps['Centrador_LOC'] = (centrador(), (0.30, 0.30, 0.32))
    z_pale = PALE_TOP_W - PALE_H
    comps['Pale_base'] = (pale(base_only=True).translate((PALE_C[0], PALE_C[1], z_pale)), (0.55, 0.55, 0.57))
    comps['Pale_placa_Duplo'] = (pale(top_only=True).translate((PALE_C[0], PALE_C[1], z_pale)), (0.98, 0.82, 0.05))
    comps['Surtidor'] = (surtidor(), (0.85, 0.87, 0.90))
    cols = [(0.95, 0.80, 0.05), (0.85, 0.10, 0.10), (0.10, 0.35, 0.85), (0.10, 0.60, 0.20)]
    qbr = []
    for k in range(SURT_N):
        rot, c = surt_brick_pose(k)
        qbr.append(transform(duplo(), rot, c))
    comps['Piezas_en_surtidor'] = (union(qbr), (0.95, 0.80, 0.05))
    # figura montada (referencia, para comprobar con el programa)
    fig = []
    for c in brick_poses_pale(FIG):
        fig.append(duplo().translate(tuple(c)))
    comps['Referencia_figura_montada'] = (union(fig), (0.85, 0.10, 0.10))
    comps['Pieza_Duplo_2x2_origen'] = (duplo(), (0.95, 0.80, 0.05))
    comps['Pale_completo_origen'] = (pale(), (0.98, 0.82, 0.05))

    assy = cq.Assembly(name='Planta_PGM60')
    for name, (wp, col) in comps.items():
        if name.endswith('_origen') or name.startswith('Referencia'):
            continue
        assy.add(wp, name=name, color=cq.Color(*col))
    os.makedirs(OUT + '/STEP', exist_ok=True); os.makedirs(OUT + '/STL', exist_ok=True)
    assy.save(OUT + '/Planta_completa.step')
    for name, (wp, col) in comps.items():
        cq.exporters.export(wp, f'{OUT}/STEP/{name}.step')
        cq.exporters.export(wp, f'{OUT}/STL/{name}.stl', tolerance=0.2, angularTolerance=0.2)
        print('ok', name)
