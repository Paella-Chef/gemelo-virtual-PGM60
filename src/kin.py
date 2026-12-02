"""Cinemática aproximada IRB/CRB 1100-4/0.58 (derivada de la estación) + utilidades RAPID."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares

D1, A2, A3X, A3Z, D6 = 327.0, 280.0, 300.0, 10.0, 64.0
LIM = np.radians([[-230, 230], [-115, 113], [-205, 55], [-230, 230], [-125, 120], [-400, 400]])
TOOL0 = R.from_euler('y', 90, degrees=True)  # orientación de la brida en pose cero


def fk(q):
    q1, q2, q3, q4, q5, q6 = q
    R1 = R.from_euler('z', q1)
    R2 = R1 * R.from_euler('y', q2)
    j3 = np.array([0, 0, D1]) + R2.apply([0, 0, A2])
    R3 = R2 * R.from_euler('y', q3)
    wc = j3 + R3.apply([A3X, 0, A3Z])
    Rw = R3 * R.from_euler('x', q4) * R.from_euler('y', q5) * R.from_euler('x', q6)
    fl = wc + Rw.apply([D6, 0, 0])
    return fl, Rw * TOOL0


def quat_rapid(qr):  # [q1..q4] RAPID (w,x,y,z) -> scipy
    w, x, y, z = qr
    return R.from_quat([x, y, z, w])


def to_rapid(rot):
    x, y, z, w = rot.as_quat()
    return [w, x, y, z]


class Pose:
    def __init__(s, p, rot):
        s.p = np.array(p, float); s.r = rot

    def __repr__(s):
        return f"Pose({np.round(s.p,2)}, {np.round(to_rapid(s.r),4)})"


def rt(trans, q):
    return Pose(trans, quat_rapid(q))


def Offs(p, x, y, z):
    return Pose(p.p + [x, y, z], p.r)


def RelTool(p, x, y, z, rx=0, ry=0, rz=0):
    r = p.r * R.from_euler('xyz', [rx, ry, rz], degrees=True)
    return Pose(p.p + p.r.apply([x, y, z]), r)


def ik(target, tool=None, q0=None):
    """target: Pose del TCP; tool: Pose del TCP en brida."""
    if tool is None:
        tool = Pose([0, 0, 0], R.identity())
    # pose de la brida
    fr = target.r * tool.r.inv()
    fp = target.p - fr.apply(tool.p)
    best = None
    seeds = [q0] if q0 is not None else []
    seeds += [np.radians(s) for s in ([0, 30, -30, 0, 60, 0], [60, 40, -20, 0, 50, 0], [-40, 40, -20, 0, 50, 0],
                                         [0, 60, 0, 0, 30, 0], [90, 70, -10, 90, 60, 0], [-90, 70, -10, -90, 60, 0])]
    for s in seeds:
        def res(q):
            p, r = fk(q)
            dr = (r.inv() * fr).as_rotvec()
            return np.concatenate([p - fp, dr * 200])
        sol = least_squares(res, s, bounds=(LIM[:, 0], LIM[:, 1]))
        err = np.linalg.norm(sol.fun)
        if best is None or err < best[1]:
            best = (sol.x, err)
        if err < 1e-3 and q0 is not None:
            break
    return best
