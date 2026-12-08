"""Kinematics + motion planner for the KUKA LBR iiwa 7 R800 (pure Python, no dependencies).

Used by the desktop teach pendant (pendant_app.py) to simulate programs exactly like the web
pendant does. Units: mm, rad, s. Cartesian orientation = KUKA A, B, C (rotation about Z, Y', X'').

Data sheet values (LBR iiwa 7 R800):
  joint limits  A1..A7 = +-170, 120, 170, 120, 170, 120, 175 deg
  max speeds    A1..A7 = 98, 98, 100, 130, 140, 180, 180 deg/s
  link offsets  base->A2 340 mm, A2->A4 400 mm, A4->A6 400 mm, A6->flange 126 mm (zero pose: 1266 mm)
"""

import math

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
LIM_DEG = [170, 120, 170, 120, 170, 120, 175]
LIM = [v * D2R for v in LIM_DEG]
VMAX = [v * D2R for v in (98, 98, 100, 130, 140, 180, 180)]
OFF = [157.5, 182.5, 210.0, 190.0, 210.0, 190.0, 81.0]
FLANGE = 45.0
AX = [(0, 0, 1), (0, 1, 0), (0, 0, 1), (0, -1, 0), (0, 0, 1), (0, 1, 0), (0, 0, 1)]
HOME_DEG = [0, 20, 0, -80, 0, 80, 0]
DT = 0.02
CART = ("LIN", "LIN_REL", "CIRC")
TYPE_NAME = {"PTP_J": "PTP J", "PTP_C": "PTP", "LIN": "LIN", "CIRC": "CIRC", "LIN_REL": "LIN REL", "WAIT": "WAIT"}


# ----------------------------------------------------------------------------- vectors / rotations
def v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_scl(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def v_norm(a): return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
def v_unit(a):
    n = v_norm(a) or 1.0
    return v_scl(a, 1.0 / n)
def v_lerp(a, b, s): return (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s)
def clamp(v, a, b): return a if v < a else (b if v > b else v)


I3 = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


def mm(A, B):
    return (A[0] * B[0] + A[1] * B[3] + A[2] * B[6], A[0] * B[1] + A[1] * B[4] + A[2] * B[7], A[0] * B[2] + A[1] * B[5] + A[2] * B[8],
            A[3] * B[0] + A[4] * B[3] + A[5] * B[6], A[3] * B[1] + A[4] * B[4] + A[5] * B[7], A[3] * B[2] + A[4] * B[5] + A[5] * B[8],
            A[6] * B[0] + A[7] * B[3] + A[8] * B[6], A[6] * B[1] + A[7] * B[4] + A[8] * B[7], A[6] * B[2] + A[7] * B[5] + A[8] * B[8])


def mv(A, v):
    return (A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2])


def tr(A): return (A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8])


def Rx(t):
    c, s = math.cos(t), math.sin(t)
    return (1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)


def Ry(t):
    c, s = math.cos(t), math.sin(t)
    return (c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c)


def Rz(t):
    c, s = math.cos(t), math.sin(t)
    return (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)


AXR = [Rz, Ry, Rz, lambda t: Ry(-t), Rz, Ry, Rz]


def expR(w):
    th = v_norm(w)
    if th < 1e-12:
        return I3
    x, y, z = v_scl(w, 1.0 / th)
    c, s = math.cos(th), math.sin(th)
    v = 1 - c
    return (c + x * x * v, x * y * v - z * s, x * z * v + y * s, y * x * v + z * s, c + y * y * v, y * z * v - x * s,
            z * x * v - y * s, z * y * v + x * s, c + z * z * v)


def logR(R):
    th = math.acos(clamp((R[0] + R[4] + R[8] - 1) / 2.0, -1.0, 1.0))
    if th < 1e-9:
        return (0.0, 0.0, 0.0)
    if th > math.pi - 1e-3:
        x = math.sqrt(max(0.0, (R[0] + 1) / 2)); y = math.sqrt(max(0.0, (R[4] + 1) / 2)); z = math.sqrt(max(0.0, (R[8] + 1) / 2))
        sg = lambda v: -1.0 if v < 0 else 1.0  # noqa: E731
        if x >= y and x >= z:
            y *= sg(R[1] + R[3]); z *= sg(R[2] + R[6])
        elif y >= z:
            x *= sg(R[1] + R[3]); z *= sg(R[5] + R[7])
        else:
            x *= sg(R[2] + R[6]); y *= sg(R[5] + R[7])
        return v_scl(v_unit((x, y, z)), th)
    k = th / (2 * math.sin(th))
    return ((R[7] - R[5]) * k, (R[2] - R[6]) * k, (R[3] - R[1]) * k)


def abcR(a, b, c): return mm(mm(Rz(a), Ry(b)), Rx(c))
def rAbc(R): return (math.atan2(R[3], R[0]), math.atan2(-R[6], math.hypot(R[0], R[3])), math.atan2(R[7], R[8]))
def pmul(A, B): return (v_add(A[0], mv(A[1], B[0])), mm(A[1], B[1]))
def pose_from_arr(a): return ((float(a[0]), float(a[1]), float(a[2])), abcR(a[3] * D2R, a[4] * D2R, a[5] * D2R))


def pose_to_arr(P):
    r = rAbc(P[1])
    return [P[0][0], P[0][1], P[0][2], r[0] * R2D, r[1] * R2D, r[2] * R2D]


def slerpR(R0, R1, s): return mm(R0, expR(v_scl(logR(mm(tr(R0), R1)), s)))
def deg(q): return [v * R2D for v in q]
def rad(q): return [v * D2R for v in q]


# ----------------------------------------------------------------------------- kinematics
def fk(q, tcp=None):
    """Returns (joints [(origin, axis)], flange pose, tcp pose)."""
    R = I3
    p = (0.0, 0.0, 0.0)
    J = []
    for i in range(7):
        o = OFF[i]
        p = (p[0] + R[2] * o, p[1] + R[5] * o, p[2] + R[8] * o)
        J.append((p, mv(R, AX[i])))
        R = mm(R, AXR[i](q[i]))
    fl = ((p[0] + R[2] * FLANGE, p[1] + R[5] * FLANGE, p[2] + R[8] * FLANGE), R)
    return J, fl, (pmul(fl, tcp) if tcp else fl)


def solve6(A, b):
    M = [list(A[i]) + [b[i]] for i in range(6)]
    for c in range(6):
        p = max(range(c, 6), key=lambda r: abs(M[r][c]))
        M[c], M[p] = M[p], M[c]
        d = M[c][c] or 1e-12
        Mc = M[c]
        for r in range(6):
            if r != c:
                f = M[r][c] / d
                if f:
                    Mr = M[r]
                    for k in range(c, 7):
                        Mr[k] -= f * Mc[k]
    return [M[i][6] / (M[i][i] or 1e-12) for i in range(6)]


def ik(T, seed, tcp, iters=80, ref=None, kn=0.05, acc_p=0.1, acc_o=1e-3):
    """Damped least squares IK with null-space pull to `ref`. Returns (q, ok, pos_err_mm, ori_err_rad)."""
    q = list(seed)
    ref = ref or seed
    pe = oe = 1e9
    for k in range(iters + 1):
        J, _, t = fk(q, tcp)
        ep = v_scl(v_sub(T[0], t[0]), 0.001)
        eo = logR(mm(T[1], tr(t[1])))
        pe, oe = v_norm(ep) * 1000.0, v_norm(eo)
        if pe < 0.05 and oe < 5e-4:
            return q, True, pe, oe
        if k == iters:
            break
        n = v_norm(ep)
        if n > 0.05:
            ep = v_scl(ep, 0.05 / n)
        n = v_norm(eo)
        if n > 0.3:
            eo = v_scl(eo, 0.3 / n)
        Jm = [[0.0] * 7 for _ in range(6)]
        for i in range(7):
            pj, z = J[i]
            v = v_cross(z, v_scl(v_sub(t[0], pj), 0.001))
            Jm[0][i], Jm[1][i], Jm[2][i] = v
            Jm[3][i], Jm[4][i], Jm[5][i] = z
        A = [[sum(Jm[i][c] * Jm[j][c] for c in range(7)) + (4e-4 if i == j else 0.0) for j in range(6)] for i in range(6)]
        y = solve6(A, list(ep) + list(eo))
        dq = [sum(Jm[i][c] * y[i] for i in range(6)) for c in range(7)]
        z = [kn * (ref[c] - q[c]) - (math.copysign((abs(q[c]) - LIM[c] * 0.85) * 0.2, q[c]) if abs(q[c]) > LIM[c] * 0.85 else 0.0)
             for c in range(7)]
        if any(z):
            yz = solve6(A, [sum(Jm[i][c] * z[c] for c in range(7)) for i in range(6)])
            for c in range(7):
                dq[c] += z[c] - sum(Jm[i][c] * yz[i] for i in range(6))
        m = max(abs(v) for v in dq)
        if m > 0.25:
            dq = [v * 0.25 / m for v in dq]
        q = [clamp(q[c] + dq[c], -LIM[c] * 0.999, LIM[c] * 0.999) for c in range(7)]
    return q, (pe < acc_p and oe < acc_o), pe, oe


def ik_best(T, q, tcp):
    home = rad(HOME_DEG)
    az = clamp(math.atan2(T[0][1], T[0][0]), -LIM[0] * 0.95, LIM[0] * 0.95)
    best, bd = None, 1e9
    for s in (q, [az] + home[1:], home):
        r = ik(T, s, tcp, iters=300, ref=s, kn=0.05)
        if r[1]:
            d = sum(abs(v - q[c]) for c, v in enumerate(r[0]))
            if d < bd:
                bd, best = d, r[0]
    return best


# ----------------------------------------------------------------------------- planner
SING_MSG = ("The robot cannot follow this path: a point is out of reach, at a joint limit or too close to a "
            "singularity (arm stretched / axes in line). Use PTP, change the points or the orientation.")


class Cfg(object):
    """Planner settings (same keys as the robot's r2_* settings)."""

    def __init__(self, s):
        n = lambda k, d: float(s.get(k, d))  # noqa: E731
        self.jv, self.ja = n("joint_vel_rel", 0.2), n("joint_acc_rel", 0.2)
        self.cv, self.ca, self.ov = n("cart_vel", 100), n("cart_acc", 200), n("cart_ori_vel", 0.5)
        self.tcp = ((n("tcp_x", 0), n("tcp_y", 0), n("tcp_z", 0)),
                    abcR(n("tcp_a", 0) * D2R, n("tcp_b", 0) * D2R, n("tcp_c", 0) * D2R))


def circle(A, B, C):
    ab, ac = v_sub(B, A), v_sub(C, A)
    n = v_cross(ab, ac)
    nn = v_norm(n)
    if nn < 1e-6 or nn < 1e-3 * v_norm(ab) * v_norm(ac):
        return None
    ctr = v_add(A, v_scl(v_add(v_scl(v_cross(n, ab), v_dot(ac, ac)), v_scl(v_cross(ac, n), v_dot(ab, ab))), 1.0 / (2 * nn * nn)))
    u = v_unit(v_sub(A, ctr))
    v = v_cross(v_unit(n), u)
    d = v_sub(C, ctr)
    ang = math.atan2(v_dot(d, v), v_dot(d, u))
    if ang <= 0:
        ang += 2 * math.pi
    return {"ctr": ctr, "r": v_norm(v_sub(A, ctr)), "u": u, "v": v, "ang": ang}


def seg_at(sg, s):
    if sg["type"] == "CIRC":
        a = sg["ang"] * s
        p = v_add(sg["ctr"], v_add(v_scl(sg["u"], sg["r"] * math.cos(a)), v_scl(sg["v"], sg["r"] * math.sin(a))))
    else:
        p = v_lerp(sg["P0"], sg["P1"], s)
    return p, slerpR(sg["R0"], sg["R1"], s)


def joint_seg(q0, q1, sp, C, step, out):
    jv, ja = clamp(C.jv * sp, 0.01, 1.0), clamp(C.ja, 0.01, 1.0)
    T = 0.0
    for c in range(7):
        d = abs(q1[c] - q0[c])
        T = max(T, 1.875 * d / (VMAX[c] * jv), math.sqrt(5.77 * d / (VMAX[c] * 4 * ja)))
    n = max(1, int(math.ceil(T / DT)))
    for f in range(1, n + 1):
        x = f / float(n)
        s = x * x * x * (10 - 15 * x + 6 * x * x)
        out["frames"].append(([v + (q1[c] - v) * s for c, v in enumerate(q0)], step))


def sample_chain(chain, q0, C, out):
    n = len(chain)
    a, b, rb = [0.0] * n, [1.0] * n, [0.0] * n
    for k in range(n - 1):
        A, B = chain[k], chain[k + 1]
        if not A["blend"] > 0 or A["L"] < 1 or B["L"] < 1:
            continue
        r = min(A["blend"], A["L"] * 0.5, B["L"] * 0.5)
        rb[k], b[k], a[k + 1] = r, 1 - r / A["L"], r / B["L"]
    K = C.cv / max(1e-3, C.ov)
    G, stops = [], []
    for k in range(n):
        sg = chain[k]
        span = b[k] - a[k]
        vmax = max(1.0, C.cv * sg["speed"])
        m = max(2, int(math.ceil(max(sg["L"] * span, sg["angR"] * span * K) / 2.0)))
        for j in range(0 if k == 0 else 1, m + 1):
            p, R = seg_at(sg, a[k] + span * j / float(m))
            G.append([p, R, vmax, sg["step"]])
        if k < n - 1 and rb[k] > 0:
            P0 = G[-1]
            B = chain[k + 1]
            p2, R2 = seg_at(B, a[k + 1])
            m2 = max(4, int(math.ceil(rb[k])))
            vb = min(vmax, max(1.0, C.cv * B["speed"]))
            for j in range(1, m2 + 1):
                t = j / float(m2)
                p = v_add(v_add(v_scl(P0[0], (1 - t) * (1 - t)), v_scl(sg["P1"], 2 * t * (1 - t))), v_scl(p2, t * t))
                G.append([p, slerpR(P0[1], R2, t), vb, sg["step"]])
        elif k < n - 1:
            stops.append(len(G) - 1)
    N = len(G)
    e = [0.0] * N
    for i in range(1, N):
        e[i] = math.hypot(v_norm(v_sub(G[i][0], G[i - 1][0])), v_norm(logR(mm(tr(G[i - 1][1]), G[i][1]))) * K)
    v = [g[2] for g in G]
    v[0] = v[-1] = 0.0
    for i in stops:
        v[i] = 0.0
    for i in range(1, N):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * C.ca * e[i]))
    for i in range(N - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * C.ca * e[i + 1]))
    t = [0.0] * N
    for i in range(1, N):
        vs = v[i - 1] + v[i]
        t[i] = t[i - 1] + (2 * e[i] / vs if vs > 1e-9 else 0.0)
    Tt = t[-1]
    nF = max(1, int(math.ceil(Tt / DT)))
    q, idx = list(q0), 1
    for f in range(1, nF + 1):
        tt = min(Tt, f * DT)
        while idx < N - 1 and t[idx] < tt:
            idx += 1
        g0, g1 = G[idx - 1], G[idx]
        w = clamp((tt - t[idx - 1]) / (t[idx] - t[idx - 1]), 0.0, 1.0) if t[idx] > t[idx - 1] else 1.0
        target = (v_lerp(g0[0], g1[0], w), slerpR(g0[1], g1[1], w))
        r = ik(target, q, C.tcp, iters=40, ref=q, kn=0.0, acc_p=1.0, acc_o=0.01)
        if not r[1]:
            out["errors"][g1[3]] = SING_MSG
            return None
        for c in range(7):
            if abs(r[0][c] - q[c]) / DT > VMAX[c] * 1.05:
                out["errors"][g1[3]] = ("Joint A%d would have to turn faster than its maximum here - the path passes too "
                                        "close to a singularity. The real robot would stop with an error. Use PTP, another "
                                        "path or a lower speed." % (c + 1))
                return None
        q = r[0]
        out["frames"].append((list(q), g1[3]))
    return q


def plan_program(steps, q0, C):
    """Simulates a program. Returns dict(frames=[(q, step)], errors={step: msg}, warn, targets, aux, end, time)."""
    out = {"frames": [], "errors": {}, "warn": {}, "targets": {}, "aux": {}}
    q = list(q0)
    cur = fk(q, C.tcp)[2]
    chain = []

    def flush():
        if not chain:
            return True
        r = sample_chain(list(chain), q, C, out)
        del chain[:]
        if r is None:
            return False
        q[:] = r
        return True

    if steps and steps[0]["type"] in CART:
        out["warn"][0] = "Tip: start a program with a PTP step, so the start position is always the same (KUKA: BCO run)."
    for i, st in enumerate(steps):
        typ = st["type"]
        if typ == "WAIT":
            if not flush():
                break
            for _ in range(int(round(clamp(float(st.get("t", 0)), 0, 3600) / DT))):
                out["frames"].append((list(q), i))
            out["targets"][i] = cur[0]
            continue
        if typ in ("PTP_J", "PTP_C"):
            if not flush():
                break
            if typ == "PTP_J":
                qt = rad(st["q"])
                bad = [c for c in range(7) if abs(qt[c]) > LIM[c]]
                if bad:
                    c = bad[0]
                    out["errors"][i] = "A%d = %.1f deg is outside the joint limit +-%d deg" % (c + 1, st["q"][c], LIM_DEG[c])
                    break
            else:
                qt = ik_best(pose_from_arr(st["p"]), q, C.tcp)
                if qt is None:
                    out["errors"][i] = "This pose cannot be reached (too far away, too close to the base or blocked by a joint limit)."
                    break
            joint_seg(q, qt, clamp(st["speed"] / 100.0, 0.01, 1.0), C, i, out)
            q[:] = qt
            cur = fk(q, C.tcp)[2]
            out["targets"][i] = cur[0]
            continue
        T = pmul(cur, pose_from_arr(st["p"])) if typ == "LIN_REL" else pose_from_arr(st["p"])
        if ik_best(T, q, C.tcp) is None:
            out["errors"][i] = "The end point of this step cannot be reached (too far away, too close to the base or blocked by a joint limit)."
            break
        sg = {"type": typ, "step": i, "speed": clamp(st["speed"] / 100.0, 0.01, 1.0), "blend": max(0.0, float(st.get("blend", 0))),
              "P0": cur[0], "P1": T[0], "R0": cur[1], "R1": T[1]}
        if typ == "CIRC":
            c = circle(cur[0], tuple(st["aux"]), T[0])
            if c is None:
                out["errors"][i] = "Start, auxiliary and end point lie on one line (or are the same) - no circle possible. Move the auxiliary point."
                break
            sg.update(c)
            out["aux"][i] = tuple(st["aux"])
        sg["L"] = sg["r"] * sg["ang"] if typ == "CIRC" else v_norm(v_sub(T[0], cur[0]))
        sg["angR"] = v_norm(logR(mm(tr(cur[1]), T[1])))
        if sg["L"] < 0.05 and sg["angR"] < 1e-4:
            out["warn"][i] = "The tool is already at this point - this step does nothing."
        chain.append(sg)
        cur = T
        out["targets"][i] = T[0]
        nx = steps[i + 1] if i + 1 < len(steps) else None
        if not sg["blend"] > 0 or nx is None or nx["type"] not in CART:
            if not flush():
                break
    if not out["errors"]:
        flush()
    out["end"] = list(q)
    out["time"] = len(out["frames"]) * DT
    return out


# ----------------------------------------------------------------------------- programs
def clean_prog(p):
    """Validates a program dict (same JSON format as the web pendant). Raises ValueError."""
    if not isinstance(p, dict) or not isinstance(p.get("steps"), list):
        raise ValueError("no steps")
    if len(p["steps"]) > 500:
        raise ValueError("more than 500 steps")

    def nums(a, n, what):
        if not isinstance(a, list) or len(a) != n or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                                               and math.isfinite(v) and abs(v) <= 100000 for v in a):
            raise ValueError("%s must be %d numbers" % (what, n))
        return [float(v) for v in a]

    def fin(v, lo, hi, d):
        return clamp(float(v), lo, hi) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else d

    steps = []
    for i, s in enumerate(p["steps"]):
        if not isinstance(s, dict) or s.get("type") not in TYPE_NAME:
            raise ValueError("step %d: unknown type" % (i + 1))
        if s["type"] == "WAIT":
            steps.append({"type": "WAIT", "t": fin(s.get("t"), 0, 3600, 1.0)})
            continue
        o = {"type": s["type"], "speed": fin(s.get("speed"), 1, 100, 50.0), "blend": fin(s.get("blend"), 0, 200, 0.0)}
        if s["type"] == "PTP_J":
            o["q"] = nums(s.get("q"), 7, "step %d joints" % (i + 1))
        else:
            o["p"] = nums(s.get("p"), 6, "step %d pose" % (i + 1))
        if s["type"] == "CIRC":
            o["aux"] = nums(s.get("aux"), 3, "step %d auxiliary point" % (i + 1))
        steps.append(o)
    return {"name": str(p.get("name") or "program")[:60], "steps": steps}


def prog_line(st):
    """Program step -> robot PROG_ADD command (rad, mm)."""
    fx = lambda v: "%.5f" % v  # noqa: E731
    if st["type"] == "WAIT":
        return "PROG_ADD WAIT " + fx(st["t"])
    sp, bl = fx(clamp(st["speed"] / 100.0, 0.01, 1.0)), fx(clamp(st.get("blend", 0), 0, 200))
    cart = lambda p: " ".join(fx(v) for v in p[:3] + [x * D2R for x in p[3:6]])  # noqa: E731
    if st["type"] == "PTP_J":
        return "PROG_ADD PTP_J %s %s %s" % (sp, bl, " ".join(fx(v) for v in rad(st["q"])))
    if st["type"] == "CIRC":
        return "PROG_ADD CIRC %s %s %s %s" % (sp, bl, " ".join(fx(v) for v in st["aux"]), cart(st["p"]))
    return "PROG_ADD %s %s %s %s" % (st["type"], sp, bl, cart(st["p"]))


def _J(q, sp=50, bl=0): return {"type": "PTP_J", "q": list(q), "speed": sp, "blend": bl}
def _C(p, sp=50, bl=0): return {"type": "PTP_C", "p": p, "speed": sp, "blend": bl}
def _L(p, sp=100, bl=0): return {"type": "LIN", "p": p, "speed": sp, "blend": bl}
def _CI(aux, p, sp=100, bl=0): return {"type": "CIRC", "aux": aux, "p": p, "speed": sp, "blend": bl}
def _LR(d, sp=50, bl=0): return {"type": "LIN_REL", "p": d, "speed": sp, "blend": bl}
def _W(t): return {"type": "WAIT", "t": t}
def _P(x, y, z): return [x, y, z, 180, 0, 180]   # tool pointing down


H = HOME_DEG
EXAMPLES = {
    "Square with LIN": [_J(H), _C(_P(500, -150, 400)), _L(_P(650, -150, 400)), _L(_P(650, 150, 400)), _L(_P(500, 150, 400)),
                        _L(_P(500, -150, 400)), _J(H)],
    "Square with blending (40 mm)": [_J(H), _C(_P(500, -150, 400)), _L(_P(650, -150, 400), 100, 40), _L(_P(650, 150, 400), 100, 40),
                                     _L(_P(500, 150, 400), 100, 40), _L(_P(500, -150, 400)), _J(H)],
    "Circle with two CIRC": [_J(H), _C(_P(575, -120, 400)), _CI([695, 0, 400], _P(575, 120, 400)),
                             _CI([455, 0, 400], _P(575, -120, 400)), _J(H)],
    "Pick and place": [_J(H), _C(_P(500, -200, 450)), _LR([0, 0, 100, 0, 0, 0], 30), _W(1), _LR([0, 0, -100, 0, 0, 0]),
                       _C(_P(500, 200, 450)), _LR([0, 0, 100, 0, 0, 0], 30), _W(1), _LR([0, 0, -100, 0, 0, 0]), _J(H)],
    "PTP vs LIN (compare the paths)": [_J(H), _C(_P(450, -300, 350)), _C(_P(450, 300, 350)), _W(0.5), _L(_P(450, -300, 350)), _J(H)],
    "Out of reach (error demo)": [_J(H), _L(_P(950, 0, 400)), _J(H)],
}
