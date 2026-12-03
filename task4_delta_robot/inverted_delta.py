# Task 4 - inverted Delta robot (L08)
# 4.1 FK function + workspace point cloud
# 4.2 2D path (trefoil)  4.3 3D path (helix "sandglass") -> IK + animation
# run: python inverted_delta.py 1     (mechanism 1)
#      python inverted_delta.py 2     (mechanism 2)
#      add "gif" at the end to also save GIFs (slow)

import sys
import numpy as np

# ---------- parameters from the slide [mm, deg] ----------
MECH = {
    1: {'ring': 100, 'L1': 60, 'L2': 108, 'ra': 134.46, 'rc': 29.45, 'th_min': 0, 'th_max': 90},
    2: {'ring': 37.5, 'L1': 35, 'L2': 45, 'ra': 56, 'rc': 9, 'th_min': 5, 'th_max': 120},
}
# path sizes I checked fit inside each workspace (code re-checks every point)
PATHS = {
    1: {'z': -32, 'trefoil': 50, 'helix_r': 18, 'helix_h': 55},
    2: {'z': -4, 'trefoil': 28, 'helix_r': 22, 'helix_h': 30},
}

mech = 1
if len(sys.argv) > 1 and sys.argv[1] in ['1', '2']:
    mech = int(sys.argv[1])
p = MECH[mech]
L1 = p['L1']
L2 = p['L2']
ra = p['ra']
rc = p['rc']
TH_MIN = np.radians(p['th_min'])
TH_MAX = np.radians(p['th_max'])

# ---------- leg directions ----------
# leg i at angle -90, 30, 150 deg (120 deg apart)
# u = unit vector pointing OUT from centre, w = sideways (tangent)
leg_angles = np.radians([-90, 30, 150])
u = []
w = []
for ang in leg_angles:
    u.append(np.array([np.cos(ang), np.sin(ang), 0]))
    w.append(np.array([-np.sin(ang), np.cos(ang), 0]))
Z = np.array([0, 0, 1])

# A_i = actuated joints on the base plane (z = 0)
A = []
for i in range(3):
    A.append(ra * u[i])


def elbow(i, th):
    # B_i = A_i + L1*(cos(th) * towards centre + sin(th) * up)
    return A[i] + L1 * (np.cos(th) * (-u[i]) + np.sin(th) * Z)


# ---------- 4.1 FORWARD KINEMATICS (3 spheres) ----------
# platform centre P is at distance L2 from every point S_i = B_i - rc*u_i
# (shift each sphere by the platform radius -> all 3 spheres meet at P)
def fk(th):
    S = []
    for i in range(3):
        S.append(elbow(i, th[i]) - rc * u[i])
    S1, S2, S3 = S
    # sphere i:  |P - S_i|^2 = L2^2
    # sphere2 - sphere1 and sphere3 - sphere1 -> 2 plane equations:
    #   2*(S_i - S1) . P = |S_i|^2 - |S1|^2
    n1 = 2 * (S2 - S1)
    n2 = 2 * (S3 - S1)
    b1 = S2 @ S2 - S1 @ S1
    b2 = S3 @ S3 - S1 @ S1
    # the 2 planes cut in a line: P = p0 + t*dirn
    dirn = np.cross(n1, n2)
    if np.linalg.norm(dirn) < 1e-9:
        return None
    # p0 = point on both planes (least squares picks one)
    p0 = np.linalg.lstsq(np.array([n1, n2]), np.array([b1, b2]), rcond=None)[0]
    # put the line into sphere 1: |p0 + t*dirn - S1|^2 = L2^2 -> a t^2 + 2 b t + c = 0
    k = p0 - S1
    qa = dirn @ dirn
    qb = dirn @ k
    qc = k @ k - L2 ** 2
    disc = qb ** 2 - qa * qc
    if disc < 0:
        return None                     # spheres do not meet -> pose impossible
    t1 = (-qb + np.sqrt(disc)) / qa
    t2 = (-qb - np.sqrt(disc)) / qa
    P1 = p0 + t1 * dirn
    P2 = p0 + t2 * dirn
    if P1[2] < P2[2]:                   # keep the LOWER one (platform hangs below elbows)
        return P1
    return P2


# ---------- INVERSE KINEMATICS (one leg at a time) ----------
# C_i = P + rc*u_i. Write C_i in the leg's own axes: (along u, along w, height h)
# |B_i - C_i| = L2  ->  (ra - L1 cos t - cu)^2 + cw^2 + (L1 sin t - h)^2 = L2^2
# expand -> A cos t + B sin t = K
#   D = ra - cu,  A = 2 D L1,  B = 2 h L1,  K = D^2 + L1^2 + cw^2 + h^2 - L2^2
# -> t = atan2(B, A) +- acos(K / sqrt(A^2 + B^2))
def ik(P, prev=None):
    th = np.zeros(3)
    for i in range(3):
        C = P + rc * u[i]
        cu = C @ u[i]
        cw = C @ w[i]
        h = C[2]
        D = ra - cu
        Aa = 2 * D * L1
        Bb = 2 * h * L1
        K = D ** 2 + L1 ** 2 + cw ** 2 + h ** 2 - L2 ** 2
        r = np.sqrt(Aa ** 2 + Bb ** 2)
        if abs(K) > r:
            return None                 # out of reach
        base = np.arctan2(Bb, Aa)
        off = np.arccos(K / r)
        good = []
        for t in [base + off, base - off]:
            t = np.arctan2(np.sin(t), np.cos(t))          # wrap to [-pi, pi]
            inside = TH_MIN - 1e-9 <= t <= TH_MAX + 1e-9  # joint limits
            elbow_above = L1 * np.sin(t) >= h - 1e-9      # same branch as FK
            if inside and elbow_above:
                good.append(t)
        if len(good) == 0:
            return None
        if prev is not None and len(good) == 2:           # stay close to last angle
            if abs(good[1] - prev[i]) < abs(good[0] - prev[i]):
                good = [good[1]]
        th[i] = good[0]
    return th


# ---------- 4.1 WORKSPACE: try many angle combos, keep the reachable ones ----------
def workspace(n=26):
    pts = []
    grid = np.linspace(TH_MIN, TH_MAX, n)
    for t1 in grid:
        for t2 in grid:
            for t3 in grid:
                P = fk(np.array([t1, t2, t3]))
                if P is not None:
                    pts.append(P)
    return np.array(pts)


# ---------- paths ----------
def trefoil(size, z, n=600):
    # 3-leaf rose: r = size*cos(3t)
    pts = []
    for t in np.linspace(0, 2 * np.pi, n):
        r = size * np.cos(3 * t)
        pts.append([r * np.cos(t), r * np.sin(t), z])
    return np.array(pts)


def sandglass(r_max, height, z_mid, turns=4, n=800):
    # helix whose radius goes wide -> narrow -> wide while z goes up
    pts = []
    for s in np.linspace(0, 1, n):
        z = z_mid + (s - 0.5) * height
        r = r_max * (0.15 + 0.85 * abs(2 * s - 1))
        a = 2 * np.pi * turns * s
        pts.append([r * np.cos(a), r * np.sin(a), z])
    return np.array(pts)


def solve_path(path):
    # IK for every point; stop if one is unreachable
    angles = []
    prev = None
    for P in path:
        th = ik(P, prev)
        if th is None:
            return None
        angles.append(th)
        prev = th
    return np.array(angles)


# ---------- drawing ----------
def draw_base(ax):
    a = np.linspace(0, 2 * np.pi, 100)
    ax.plot(p['ring'] * np.cos(a), p['ring'] * np.sin(a), 0 * a, 'b-', lw=1)   # base ring
    for i in range(3):
        ax.scatter(A[i][0], A[i][1], A[i][2], color='g')
        ax.text(A[i][0], A[i][1], A[i][2], ' A' + str(i + 1))


def draw_robot(ax, th):
    P = fk(th)                       # draw with FK of the IK angles = check
    lines = []
    C = []
    for i in range(3):
        B = elbow(i, th[i])
        Ci = P + rc * u[i]
        C.append(Ci)
        lines += ax.plot([A[i][0], B[0]], [A[i][1], B[1]], [A[i][2], B[2]], 'r-', lw=2.5)   # L1
        lines += ax.plot([B[0], Ci[0]], [B[1], Ci[1]], [B[2], Ci[2]], 'k-', lw=1.5)        # L2
    C.append(C[0])
    C = np.array(C)
    lines += ax.plot(C[:, 0], C[:, 1], C[:, 2], color='orange', lw=2)                      # platform
    return lines


def animate(path, angles, title, fname, save_gif):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    fig = plt.figure(figsize=(10, 5))
    ax = fig.add_subplot(1, 2, 1, projection='3d')
    ax2 = fig.add_subplot(1, 2, 2)
    draw_base(ax)
    ax.plot(path[:, 0], path[:, 1], path[:, 2], color='purple', alpha=0.4)
    ax.set_xlim(-ra, ra)
    ax.set_ylim(-ra, ra)
    ax.set_zlim(path[:, 2].min() - 10, L1 + 10)
    ax.set_xlabel('x [mm]')
    ax.set_ylabel('y [mm]')
    ax.set_zlabel('z [mm]')
    ax.set_title(title)
    for i in range(3):
        ax2.plot(np.degrees(angles[:, i]), label='theta' + str(i + 1))
    ax2.set_xlabel('path point')
    ax2.set_ylabel('joint angle [deg]')
    ax2.set_title('IK along the path')
    ax2.grid(True)
    ax2.legend()
    trace, = ax.plot([], [], [], color='purple', lw=2)
    drawn = []
    every = 6

    def update(f):
        k = min(f * every, len(path) - 1)
        for ln in drawn:
            ln.remove()
        drawn.clear()
        drawn.extend(draw_robot(ax, angles[k]))
        trace.set_data_3d(path[:k + 1, 0], path[:k + 1, 1], path[:k + 1, 2])
        return drawn

    frames = len(path) // every + 1
    anim = FuncAnimation(fig, update, frames=frames, interval=50)
    fig.tight_layout()
    if save_gif:
        anim.save(fname + '.gif', writer=PillowWriter(fps=20))
    update(frames - 1)
    fig.savefig(fname + '.png', dpi=110)
    plt.show()


# ---------- main ----------
if __name__ == '__main__':
    import matplotlib.pyplot as plt
    save_gif = 'gif' in sys.argv
    print('mechanism', mech, p)

    # check 1: FK -> IK gives back the same angles
    rng = np.random.default_rng(0)
    worst = 0
    count = 0
    for _ in range(2000):
        th = rng.uniform(TH_MIN, TH_MAX, 3)
        P = fk(th)
        if P is None:
            continue
        th2 = ik(P)
        if th2 is not None:
            worst = max(worst, np.max(np.abs(th2 - th)))
            count += 1
    print('FK -> IK check on', count, 'poses: max error', np.degrees(worst), 'deg')

    # 4.1 workspace
    pts = workspace()
    print('workspace:', len(pts), 'points')
    print('  x', round(pts[:, 0].min(), 1), '..', round(pts[:, 0].max(), 1),
          '  y', round(pts[:, 1].min(), 1), '..', round(pts[:, 1].max(), 1),
          '  z', round(pts[:, 2].min(), 1), '..', round(pts[:, 2].max(), 1), 'mm')
    np.savetxt('mech' + str(mech) + '_workspace_points.csv', pts, delimiter=',', header='x,y,z [mm]', fmt='%.3f')

    fig = plt.figure(figsize=(14, 4.6))
    ax = fig.add_subplot(1, 3, 1, projection='3d')
    draw_base(ax)
    ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], s=1)
    ax.set_title('workspace, mechanism ' + str(mech))
    ax2 = fig.add_subplot(1, 3, 2)
    ax2.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], s=1)
    ax2.set_aspect('equal')
    ax2.set_title('top view (x-y)')
    ax3 = fig.add_subplot(1, 3, 3)
    ax3.scatter(pts[:, 0], pts[:, 2], c=pts[:, 2], s=1)
    ax3.set_aspect('equal')
    ax3.set_title('side view (x-z)')
    fig.tight_layout()
    fig.savefig('mech' + str(mech) + '_workspace.png', dpi=120)
    plt.show()

    # 4.2 trefoil (2D, constant z)
    s = PATHS[mech]
    path2 = trefoil(s['trefoil'], s['z'])
    ang2 = solve_path(path2)
    if ang2 is None:
        print('trefoil NOT reachable - make it smaller')
    else:
        print('trefoil: size', s['trefoil'], 'mm at z =', s['z'], 'mm -> all', len(path2), 'points reachable')
        animate(path2, ang2, '4.2 trefoil (mech ' + str(mech) + ')', 'mech' + str(mech) + '_2D_trefoil', save_gif)

    # 4.3 helix sandglass (3D)
    path3 = sandglass(s['helix_r'], s['helix_h'], s['z'])
    ang3 = solve_path(path3)
    if ang3 is None:
        print('sandglass NOT reachable - make it smaller')
    else:
        print('sandglass: r_max', s['helix_r'], 'mm, height', s['helix_h'], 'mm -> all', len(path3), 'points reachable')
        animate(path3, ang3, '4.3 helix sandglass (mech ' + str(mech) + ')', 'mech' + str(mech) + '_3D_sandglass', save_gif)
