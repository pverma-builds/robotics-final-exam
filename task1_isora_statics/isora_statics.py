# Task 1 - iSoRA 4-DoF arm, static forces (L10)
# given: force 5F = [fx, fy, fz] at the tool (frame 5), moment 5N = 0
# find:  1.1 joint torques tau1..tau4   1.2 Jacobian transpose
# method A: force propagation from tool to base (lecture)
# method B: tau = J^T F  -> both must give the same answer

import sympy as sp

# ---------- symbols ----------
q1, q2, q3, q4 = sp.symbols('q1 q2 q3 q4')     # joint angles
L1, L2 = sp.symbols('L1 L2')                   # upper arm, forearm
fx, fy, fz = sp.symbols('fx fy fz')            # force at tool, in frame 5
pi = sp.pi


# ---------- one DH matrix (Craig / modified DH) ----------
# i-1_T_i = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
def dh(alpha, a, d, theta):
    ca = sp.cos(alpha)
    sa = sp.sin(alpha)
    ct = sp.cos(theta)
    st = sp.sin(theta)
    T = sp.Matrix([
        [ct,      -st,      0,   a],
        [st * ca,  ct * ca, -sa, -sa * d],
        [st * sa,  ct * sa,  ca,  ca * d],
        [0,        0,        0,   1]])
    return T


# ---------- DH table (read from the drawing) ----------
#  i | alpha(i-1) | a(i-1) | d_i | theta_i
#  1 |    +90     |   0    |  0  | q1 - 90
#  2 |    -90     |   0    |  0  | q2 + 90
#  3 |    +90     |   0    |  L1 | q3 + 90
#  4 |    -90     |   0    |  0  | q4 - 90
#  5 |     0      |   L2   |  0  | 0        <- tool point
# offsets +-90 -> q = 0 is the pose in the picture (arm hanging down)
T01 = dh(pi/2,  0,  0,  q1 - pi/2)
T12 = dh(-pi/2, 0,  0,  q2 + pi/2)
T23 = dh(pi/2,  0,  L1, q3 + pi/2)
T34 = dh(-pi/2, 0,  0,  q4 - pi/2)
T45 = dh(0,     L2, 0,  0)

# chain them: base -> each frame
T02 = sp.simplify(T01 * T12)
T03 = sp.simplify(T02 * T23)
T04 = sp.simplify(T03 * T34)
T05 = sp.simplify(T04 * T45)


# ---------- print the transformation matrices (subtask) ----------
names = ['0T1', '1T2', '2T3', '3T4', '4T5']
mats = [T01, T12, T23, T34, T45]
for k in range(5):
    print(names[k], '=')
    sp.pprint(mats[k])
print('0T5 position =', list(T05[0:3, 3]))
print()


# ---------- check: q = 0 must look like the drawing ----------
zero = {q1: 0, q2: 0, q3: 0, q4: 0}
print('tool position at q=0 :', list(T05[0:3, 3].subs(zero)))    # want [0, 0, -L1-L2]
print('X5 Y5 Z5 at q=0      :', list(T05[0:3, 0].subs(zero)),
      list(T05[0:3, 1].subs(zero)), list(T05[0:3, 2].subs(zero)))  # want -Z0, X0, -Y0


# ---------- METHOD A: force propagation (tool -> base) ----------
# i_f_i = R * f(i+1)
# i_n_i = R * n(i+1) + P x f_i
# tau_i = z part of n_i
f = sp.Matrix([fx, fy, fz])     # 5f5 = given force
n = sp.Matrix([0, 0, 0])        # 5n5 = 0

link_T = [T01, T12, T23, T34, T45]   # link_T[i] = i_T_(i+1)
tau_A = [0, 0, 0, 0]

for i in [4, 3, 2, 1]:
    R = link_T[i][0:3, 0:3]     # i_R_(i+1)
    P = link_T[i][0:3, 3]       # i_P_(i+1)
    f = R * f                   # force in frame i
    n = R * n + P.cross(f)      # moment in frame i
    tau_A[i - 1] = sp.simplify(n[2])

print('\n--- 1.1 joint torques (method A) ---')
for i in range(4):
    print('tau' + str(i + 1), '=', tau_A[i])


# ---------- METHOD B: Jacobian transpose ----------
# column i of J (linear part) = Z_i x (P_tool - P_i)    (revolute joint)
frames = [T01, T02, T03, T04]
p_tool = T05[0:3, 3]

J0 = sp.zeros(3, 4)             # linear Jacobian in base frame
for i in range(4):
    z_i = frames[i][0:3, 2]     # joint axis i in base frame
    p_i = frames[i][0:3, 3]     # origin of frame i
    J0[:, i] = z_i.cross(p_tool - p_i)

# force is given in frame 5 -> rotate J into frame 5
R05 = T05[0:3, 0:3]
J5 = sp.simplify(R05.T * J0)    # 5J = 5R0 * 0J
J5T = J5.T                      # 4x3 Jacobian transpose

print('\n--- 1.2 Jacobian transpose 5J^T (4x3), one row per joint ---')
for i in range(4):
    print('row', i + 1, ':', list(J5T[i, :]))

F5 = sp.Matrix([fx, fy, fz])
tau_B = sp.simplify(J5T * F5)   # tau = J^T F


# ---------- compare A and B ----------
print('\nA - B =', [sp.simplify(tau_A[i] - tau_B[i]) for i in range(4)], '(all 0 = same answer)')


# ---------- numbers (slide gives none -> my example values) ----------
nums = {L1: 0.30, L2: 0.25,
        q1: sp.rad(30), q2: sp.rad(20), q3: sp.rad(-15), q4: sp.rad(45),
        fx: 10, fy: 5, fz: -2}
print('\nexample: L1=0.30 m, L2=0.25 m, q=[30,20,-15,45] deg, F=[10,5,-2] N')
for i in range(4):
   print('  tau' + str(i + 1), '=', round(float(tau_A[i].subs(nums)), 4), 'N*m')
