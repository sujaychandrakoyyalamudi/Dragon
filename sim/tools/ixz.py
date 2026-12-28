#!/usr/bin/env python3
"""How much a roll command turns the nose, through the product of inertia Ixz.

    /home/user/venvs/sim/bin/python tools/ixz.py

SITL's frame model knows the three moments of inertia only, so the wind runs do not show this
coupling. This is a small model of its own: roll and yaw as two coupled axes,

    Ixx p' + Jxz r' = L        Jxz p' + Izz r' = N        (Jxz = -sum(m x z), as the CAD reports it)

with controllers like ArduCopter's (angle P into a rate loop with the crossover of the tune, a
first-order motor lag, yaw torque limited to what the propellers' reaction torque can give).
It prints the swing of the nose for a quick lean of 15 degrees and for a steady rocking of
8 degrees at 1 Hz, which is what holding a place in rough air looks like.

Rule used for the airframes: the nose should swing less than about 1.5 degrees while the drone
rocks. That holds up to about |Ixz| = 0.0018 kg m2 on Dragon-L and 0.0007 on Dragon-S.
"""
import numpy as np

# name: Ixx, Izz, Jxz [kg m2], roll crossover, yaw crossover [rad/s], motor lag [s], yaw torque available [N m]
CASES = {
    "Dragon-L, final drawing":            (0.00692, 0.01463, -0.0010, 20, 6, 0.050, 0.060),
    "Dragon-L, worst tilt, pack, phone":  (0.00692, 0.01463, -0.0014, 20, 6, 0.050, 0.060),
    "Dragon-L, earlier drawing":          (0.00843, 0.01495, -0.0038, 20, 6, 0.050, 0.060),
    "Dragon-S, final drawing":            (0.00372, 0.00311, -0.0002, 30, 6, 0.030, 0.018),
    "Dragon-S, earlier drawing":          (0.00334, 0.00418, -0.0015, 30, 6, 0.030, 0.018),
}


def run(ixx, izz, jxz, w_roll, w_yaw, tau, yaw_tq_max, roll_cmd, dt=0.0005, seconds=4.0, ang_p=4.5):
    inv = np.linalg.inv(np.array([[ixx, jxz], [jxz, izz]]))
    p = r = phi = psi = 0.0
    torque_l = torque_n = 0.0
    int_roll = int_yaw = 0.0
    out = []
    for k in range(int(seconds / dt)):
        t = k * dt
        p_cmd = ang_p * (roll_cmd(t) - phi)
        r_cmd = ang_p * (0.0 - psi)
        int_roll += (p_cmd - p) * dt
        int_yaw += (r_cmd - r) * dt
        # rate loops: P with the crossover, designed on the diagonal inertia, plus a slow integral
        l_cmd = ixx * w_roll * (p_cmd - p) + ixx * w_roll * w_roll / 6 * int_roll
        n_cmd = izz * w_yaw * (r_cmd - r) + izz * w_yaw * w_yaw / 6 * int_yaw
        n_cmd = float(np.clip(n_cmd, -yaw_tq_max, yaw_tq_max))
        torque_l += (l_cmd - torque_l) * dt / tau
        torque_n += (n_cmd - torque_n) * dt / tau
        p_dot, r_dot = inv @ np.array([torque_l, torque_n])
        p += p_dot * dt
        r += r_dot * dt
        phi += p * dt
        psi += r * dt
        out.append((t, phi, psi, r))
    return np.array(out)


def quick_lean(t):      # 15 degrees in 0.4 s: a gust or a side step
    return np.radians(15) * 0.5 * (1 - np.cos(np.pi * min(t, 0.4) / 0.4))


def rocking(t):         # 8 degrees either way at 1 Hz: holding a place in rough air
    return np.radians(8) * np.sin(2 * np.pi * 1.0 * t)


def main() -> None:
    print(f"{'':36s} {'15 deg lean in 0.4 s':>26s} {'8 deg rocking at 1 Hz':>24s}")
    print(f"{'':36s} {'nose swings, turns at most':>26s} {'nose swings':>24s}")
    for name, case in CASES.items():
        a, b = run(*case, roll_cmd=quick_lean), run(*case, roll_cmd=rocking)
        swing = np.degrees(np.max(np.abs(a[:, 2])))
        rate = np.degrees(np.max(np.abs(a[:, 3])))
        tail = b[b[:, 0] > 2.0]
        steady = np.degrees((tail[:, 2].max() - tail[:, 2].min()) / 2)
        print(f"{name:36s} {swing:10.2f} deg {rate:6.1f} deg/s {steady:18.2f} deg")


if __name__ == "__main__":
    main()
