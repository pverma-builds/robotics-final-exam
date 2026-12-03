# Task 2 - UR3 dynamics, iterative Newton-Euler (L11)
# given: DH table (standard DH, UR style), masses, CoM of each link, inertia = 0
# find:  joint torques tau for any q, qd, qdd
#        + write it as  tau = M(q)*qdd + V(q,qd) + G(q)
# steps: 1) standard DH -> Craig DH (lecture uses Craig)
#        2) outward loop: omega, omega_dot, v_dot, v_dot of CoM, F, N
#        3) inward loop:  f, n, tau
#        4) check gravity part with potential energy

import numpy as np
import matplotlib.pyplot as plt

g = 9.81

# ---------- data from the slide (standard DH) ----------
a     = [0, -0.24365, -0.21325, 0, 0, 0]               # a_i [m]
d     = [0.1519, 0, 0, 0.11235, 0.08535, 0.0819]       # d_i [m]
alpha = [np.pi/2, 0, 0, np.pi/2, -np.pi/2, 0]          # alpha_i [rad]
m     = [2.0, 3.42, 1.26, 0.8, 0.8, 0.35]              # mass [kg]
com_std = [[0, -0.02, 0],                              # CoM of link i
           [0.13, 0, 0.1157],                          # in standard frame i [m]
           [0.05, 0, 0.0238],
           [0, 0, 0.01],
           [0, 0, 0.01],
           [0, 0, -0.02]]
# inertia matrices = 0 -> point masses


# ---------- basic rotations ----------
def rotx(t):
    c = np.cos(t)
    s = np.sin(t)
    return np.array([[1, 0, 0],
                     [0, c, -s],
                     [0, s, c]])


def rotz(t):
    c = np.cos(t)
    s = np.sin(t)
    return np.array([[c, -s, 0],
                     [s, c, 0],
                     [0, 0, 1]])


# ---------- step 1: standard DH -> Craig DH ----------
# standard frame i = at the END of link i
# Craig frame i    = on joint axis i
# std_i = craig_i * move a_i along x * rotate alpha_i about x
# so: alpha(i-1), a(i-1) in Craig = previous row of the std table
alpha_c = [0] + alpha[0:5]       # alpha(i-1)
a_c     = [0] + a[0:5]           # a(i-1)
d_c     = d                      # d_i same
# CoM in Craig frame i = [a_i, 0, 0] + Rx(alpha_i) * CoM_std
com = []
for i in range(6):
    p = np.array([a[i], 0, 0]) + rotx(alpha[i]) @ np.array(com_std[i])
    com.append(p)


# ---------- link rotation + position for Craig DH ----------
# (i-1)_R_i = Rx(alpha(i-1)) * Rz(q_i)
# (i-1)_P_i = [a(i-1), 0, 0] + Rx(alpha(i-1)) * [0, 0, d_i]
def link(i, qi):
    R = rotx(alpha_c[i]) @ rotz(qi)
    P = np.array([a_c[i], 0, 0]) + rotx(alpha_c[i]) @ np.array([0, 0, d_c[i]])
    return R, P


# ---------- step 2 + 3: Newton-Euler ----------
def newton_euler(q, qd, qdd, grav=g):
    Z = np.array([0, 0, 1])

    # link transforms, plus frame 7 = flange (no offset, no load)
    R = []
    P = []
    for i in range(6):
        Ri, Pi = link(i, q[i])
        R.append(Ri)
        P.append(Pi)
    R.append(np.eye(3))
    P.append(np.zeros(3))

    # base: not moving, gravity trick -> base accelerates UP with g
    w = np.zeros(3)                  # omega
    wd = np.zeros(3)                 # omega dot
    vd = np.array([0, 0, grav])      # v dot

    F = []                           # inertial force of each link
    N = []                           # inertial moment of each link

    # ---- OUTWARD: i = 0..5 ----
    for i in range(6):
        Rt = R[i].T                  # (i+1)_R_i = transpose
        w_new = Rt @ w + qd[i] * Z
        wd_new = Rt @ wd + np.cross(Rt @ w, qd[i] * Z) + qdd[i] * Z
        vd_new = Rt @ (np.cross(wd, P[i]) + np.cross(w, np.cross(w, P[i])) + vd)
        # acceleration of the CoM
        vdc = np.cross(wd_new, com[i]) + np.cross(w_new, np.cross(w_new, com[i])) + vd_new
        F.append(m[i] * vdc)         # Newton: F = m * a
        N.append(np.zeros(3))        # Euler: N = I*wd + w x I*w = 0 (I = 0)
        w = w_new
        wd = wd_new
        vd = vd_new

    # ---- INWARD: i = 6..1 ----
    f = np.zeros(3)                  # nothing at the flange
    n = np.zeros(3)
    tau = np.zeros(6)
    for i in [5, 4, 3, 2, 1, 0]:
        Rn = R[i + 1]                # i_R_(i+1)
        Pn = P[i + 1]                # i_P_(i+1)
        f_new = Rn @ f + F[i]
        n_new = N[i] + Rn @ n + np.cross(com[i], F[i]) + np.cross(Pn, Rn @ f)
        f = f_new
        n = n_new
        tau[i] = n[2]                # tau = z part of n
    return tau


# ---------- tau = M*qdd + V + G ----------
def G_of(q):                         # gravity only: qd = qdd = 0
    return newton_euler(q, np.zeros(6), np.zeros(6))


def V_of(q, qd):                     # coriolis/centrifugal: no gravity, qdd = 0
    return newton_euler(q, qd, np.zeros(6), grav=0)


def M_of(q):                         # column j = torques for qdd = unit vector j
    M = np.zeros((6, 6))
    for j in range(6):
        e = np.zeros(6)
        e[j] = 1
        M[:, j] = newton_euler(q, np.zeros(6), e, grav=0)
    return M


# ---------- check: gravity torque = d(potential energy)/dq ----------
def com_heights(q):
    # standard DH forward kinematics, z of every CoM
    T = np.eye(4)
    z = []
    for i in range(6):
        A = np.eye(4)
        A[0:3, 0:3] = rotz(q[i]) @ rotx(alpha[i])
        A[0:3, 3] = rotz(q[i]) @ np.array([a[i], 0, d[i]])
        T = T @ A
        p = T @ np.array(com_std[i] + [1])
        z.append(p[2])
    return z


def potential(q):
    U = 0
    for i in range(6):
        U = U + m[i] * g * com_heights(q)[i]
    return U


def G_check(q):
    eps = 1e-6
    G = np.zeros(6)
    for j in range(6):
        dq = np.zeros(6)
        dq[j] = eps
        G[j] = (potential(q + dq) - potential(q - dq)) / (2 * eps)
    return G


# ---------- run ----------
np.set_printoptions(precision=4, suppress=True)

print('Craig DH:  i  alpha(i-1)  a(i-1)  d_i')
for i in range(6):
    print('          ', i + 1, round(np.degrees(alpha_c[i])), a_c[i], d_c[i])
print('CoM in Craig frames:')
for i in range(6):
    print('   link', i + 1, com[i])

q = np.radians([10, -60, 45, -30, 20, 15])         # example pose
qd = np.array([0.5, -0.3, 0.4, 0.2, -0.6, 0.8])    # rad/s
qdd = np.array([1.0, 0.5, -0.8, 1.2, 0.3, -0.5])   # rad/s^2

tau = newton_euler(q, qd, qdd)
M = M_of(q)
V = V_of(q, qd)
G = G_of(q)

print('\ntau (Newton-Euler) =', tau)
print('M*qdd + V + G      =', M @ qdd + V + G)
print('\nM =\n', M)
print('V =', V)
print('G =', G)
print('\nG from energy      =', G_check(q), '(must equal G)')
print('tau6 = 0: link 6 CoM is on joint 6 axis and I = 0 -> joint 6 moves no mass')


# ---------- plot: torques on a 5 s move ----------
q_start = np.radians([0, -90, 0, -90, 0, 0])
q_end = np.radians([90, -45, -60, -45, 90, 45])
T_move = 5.0
times = np.linspace(0, T_move, 251)
tau_all = []
grav_all = []
for t in times:
    # smooth 0 -> 1 profile (cosine), and its derivatives
    s = 0.5 - 0.5 * np.cos(np.pi * t / T_move)
    sd = 0.5 * (np.pi / T_move) * np.sin(np.pi * t / T_move)
    sdd = 0.5 * (np.pi / T_move) ** 2 * np.cos(np.pi * t / T_move)
    qt = q_start + (q_end - q_start) * s
    qdt = (q_end - q_start) * sd
    qddt = (q_end - q_start) * sdd
    tau_all.append(newton_euler(qt, qdt, qddt))
    grav_all.append(G_of(qt))
tau_all = np.array(tau_all)
grav_all = np.array(grav_all)

fig, axes = plt.subplots(2, 3, figsize=(13, 6.5))
for j in range(6):
    ax = axes[j // 3][j % 3]
    ax.plot(times, tau_all[:, j], label='total tau')
    ax.plot(times, grav_all[:, j], '--', label='gravity only')
    ax.set_title('joint ' + str(j + 1))
    ax.set_xlabel('time [s]')
    ax.set_ylabel('torque [N*m]')
    ax.grid(True)
axes[0][0].legend()
fig.suptitle('UR3 joint torques (Newton-Euler)')
fig.tight_layout()
fig.savefig('torques_trajectory.png', dpi=120)
print('\nsaved torques_trajectory.png')
plt.show()
