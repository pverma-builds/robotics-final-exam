# Task 3 - 3-wheel omni robot: inverse + forward kinematics (L12)
# IK: robot velocity (Vx, Vy, w) -> wheel speeds (w1, w2, w3)
# FK: wheel speeds -> robot velocity
# paths: circle, rectangle, zig-zag; robot always faces where it drives
# run:  python omni_kinematics.py            -> plots + live animation
#       python omni_kinematics.py gif        -> also saves GIFs (slow, ~2 min)

import sys
import numpy as np

# ---------- robot size (from the lecture FK matrix, slide 21) ----------
# FK matrix entries: R/sqrt(3) = 0.0156  and  R/(3L) = 0.0524
R_WHEEL = 0.0156 * np.sqrt(3)       # wheel radius = 0.027 m
L = R_WHEEL / (3 * 0.0524)          # centre -> wheel = 0.172 m

# ---------- IK matrix (slide 20/22) ----------
# v1 =  Vx*cos30 - Vy*cos60 - L*w
# v2 =  0        + Vy       - L*w
# v3 = -Vx*cos30 - Vy*cos60 - L*w
c30 = np.cos(np.radians(30))
c60 = np.cos(np.radians(60))
J = np.array([[c30, -c60, -L],
              [0,    1,   -L],
              [-c30, -c60, -L]])
J_inv = np.linalg.inv(J)            # for FK

DT = 0.05                           # time step [s]
SPEED = 0.25                        # driving speed [m/s]
TURN_RATE = np.radians(60)          # turning on the spot [rad/s]


def ik(vx, vy, w):
    # robot velocity -> wheel angular speeds [rad/s]
    v = J @ np.array([vx, vy, w])   # wheel rim speeds [m/s]
    return v / R_WHEEL


def fk(w1, w2, w3):
    # wheel angular speeds -> robot velocity
    v = R_WHEEL * np.array([w1, w2, w3])
    return J_inv @ v                # [Vx, Vy, w]


def rot(th):
    # rotation about z (robot frame -> world frame)
    c = np.cos(th)
    s = np.sin(th)
    return np.array([[c, -s, 0],
                     [s, c, 0],
                     [0, 0, 1]])


def wrap(a):
    # angle into [-pi, pi]
    return np.arctan2(np.sin(a), np.cos(a))


# ---------- paths: list of poses [x, y, theta] every DT ----------
def circle(r=1.0):
    # theta = angle on circle + 90 deg (tangent direction)
    T = 2 * np.pi * r / SPEED       # time for one lap
    poses = []
    for t in np.arange(0, T, DT):
        phi = SPEED * t / r
        poses.append([r * np.cos(phi), r * np.sin(phi), phi + np.pi / 2])
    return np.array(poses)


def polyline(corners):
    # drive straight to next corner, then turn on the spot to face the next side
    poses = []
    x, y = corners[0]
    th = np.arctan2(corners[1][1] - y, corners[1][0] - x)
    for k in range(1, len(corners)):
        gx, gy = corners[k]
        # 1) turn on the spot to face the goal
        target = np.arctan2(gy - y, gx - x)
        turn = wrap(target - th)
        n_turn = int(abs(turn) / (TURN_RATE * DT))
        for i in range(n_turn):
            poses.append([x, y, th + turn * i / n_turn])
        th = th + turn
        # 2) drive straight
        dist = np.hypot(gx - x, gy - y)
        n_drive = int(dist / (SPEED * DT))
        for i in range(n_drive):
            poses.append([x + (gx - x) * i / n_drive, y + (gy - y) * i / n_drive, th])
        x, y = gx, gy
    poses.append([x, y, th])
    return np.array(poses)


def rectangle():
    return polyline([[0, 0], [2, 0], [2, 1.2], [0, 1.2], [0, 0]])


def zigzag():
    return polyline([[0, 0], [0.8, 0.6], [1.6, 0], [2.4, 0.6], [3.2, 0]])


# ---------- IK -> FK -> odometry ----------
def run(path):
    n = len(path)
    wheels = np.zeros((n - 1, 3))
    odom = np.zeros((n, 3))
    odom[0] = path[0]
    for k in range(n - 1):
        # world velocity from the path
        vel = (path[k + 1] - path[k]) / DT
        vel[2] = wrap(path[k + 1][2] - path[k][2]) / DT
        # world -> robot frame (J works in the robot frame)
        body = rot(odom[k][2]).T @ vel
        # IK: wheel speeds (what we send to the motors)
        wheels[k] = ik(body[0], body[1], body[2])
        # FK: back to robot velocity, then world, then integrate
        body_back = fk(wheels[k][0], wheels[k][1], wheels[k][2])
        odom[k + 1] = odom[k] + rot(odom[k][2]) @ body_back * DT
    err = np.hypot(odom[:, 0] - path[:, 0], odom[:, 1] - path[:, 1])
    return wheels, odom, err


# ---------- drawing ----------
def robot_shape(x, y, th):
    # triangle body, corners = the 3 wheels
    # wheel i drives along row i of J = (sin a, -cos a) -> wheel sits at angle a
    # wheel 1: (0.866, -0.5) -> a = 60 | wheel 2: (0, 1) -> a = 180 | wheel 3: (-0.866, -0.5) -> a = -60
    corners = []
    for ang in [60, 180, -60]:      # wheel 1, 2, 3 positions [deg]
        a = th + np.radians(ang)
        corners.append([x + L * np.cos(a), y + L * np.sin(a)])
    return np.array(corners)


def show(name, path, wheels, odom, save_gif):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(11, 4.8))
    ax.plot(path[:, 0], path[:, 1], 'g--', label='desired')
    trail, = ax.plot([], [], 'b-', label='odometry (FK)')
    body = plt.Polygon(robot_shape(0, 0, 0), color='orange')
    ax.add_patch(body)
    front, = ax.plot([], [], 'r-', lw=2)          # red line = front of robot
    ax.set_xlim(path[:, 0].min() - 0.4, path[:, 0].max() + 0.4)
    ax.set_ylim(path[:, 1].min() - 0.4, path[:, 1].max() + 0.4)
    ax.set_aspect('equal')
    ax.grid(True)
    ax.legend(loc='upper right')
    ax.set_title('omni robot: ' + name)

    t = np.arange(len(wheels)) * DT
    for i in range(3):
        ax2.plot(t, wheels[:, i], label='wheel ' + str(i + 1))
    ax2.set_xlabel('time [s]')
    ax2.set_ylabel('wheel speed [rad/s]')
    ax2.set_title('IK output')
    ax2.grid(True)
    ax2.legend()

    step = max(1, len(odom) // 150)                # ~150 frames

    def update(f):
        k = min(f * step, len(odom) - 1)
        x, y, th = odom[k]
        body.set_xy(robot_shape(x, y, th))
        front.set_data([x, x + 0.2 * np.cos(th)], [y, y + 0.2 * np.sin(th)])
        trail.set_data(odom[:k + 1, 0], odom[:k + 1, 1])
        return body, front, trail

    anim = FuncAnimation(fig, update, frames=len(odom) // step + 1, interval=40)
    fig.tight_layout()
    if save_gif:
        anim.save('omni_' + name + '.gif', writer=PillowWriter(fps=25))
    update(len(odom) // step)
    fig.savefig('omni_' + name + '_final.png', dpi=110)
    plt.show()


# ---------- main ----------
if __name__ == '__main__':
    np.set_printoptions(precision=4, suppress=True)
    print('R_wheel =', round(R_WHEEL, 4), 'm   L =', round(L, 4), 'm')
    print('IK matrix J =\n', J)
    print('FK matrix R*J^-1 (same as slide 21) =\n', R_WHEEL * J_inv)

    save_gif = 'gif' in sys.argv
    paths = {'circle': circle(), 'rectangle': rectangle(), 'zigzag': zigzag()}
    for name in paths:
        path = paths[name]
        wheels, odom, err = run(path)
        print(name, ': time', round(len(path) * DT, 1), 's, max wheel speed',
              round(np.abs(wheels).max(), 2), 'rad/s, max odometry error', round(err.max() * 1000, 3), 'mm')
        show(name, path, wheels, odom, save_gif)
