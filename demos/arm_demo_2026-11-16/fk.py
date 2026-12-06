"""Teammate's FK (ME470 Control Math/DEMO/FK_DEMO.m, commit 7f8a7b5) in Python, mm and degrees."""
import numpy as np

A1, A2 = 74.048, 616.0                     # mm, MAIN_Sphere_DEMO.m
D1, D4, D6 = 141.675 + 12.7, 184.0, 141.0  # mm (d1 includes the 12.7 mm pegboard)
AL = np.radians([-90, 0, -90, 90, -90, 0])


def dh(a, al, d, t):
    ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])


def fk(q_deg, d6=D6):
    q = np.radians(q_deg)
    a = [A1, A2, 0, 0, 0, 0]
    d = [D1, 0, 0, D4, 0, d6]
    t = [q[0], q[1] - np.pi / 2, q[2] - np.pi / 2, q[3], q[4], q[5]]
    T = np.eye(4)
    frames = [T]
    for i in range(6):
        T = T @ dh(a[i], AL[i], d[i], t[i])
        frames.append(T)
    return T, frames
