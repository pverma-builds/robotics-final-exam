# %% [markdown]
# # Part 5 — Exam Tasks: my solution
#
# Uses Parts 1–4 **as they are** (world, measurements, residuals, Jacobians, LM solver).
# New random numbers come from `rng5`, so the Part 4 numbers do not change.
#
# **5.1 graphs I compare** (all keep the same range-bearing landmark factors):
#
# | graph | what is different |
# |---|---|
# | vanilla | Part 4: odometry + loop edges i→i+12 + end→start |
# | sparse LC | odometry + only end→start |
# | dense LC | odometry + loop edges i→i+6, i+12, i+18 + end→start |
# | ring edges | vanilla + landmark–landmark edges (neighbours on the same blob) |
# | Schur | vanilla, but each LM step removes the landmarks first (Schur complement) |
# | dense + ring | both ideas together |

# %%
# ---------- new factor types ----------
rng5 = np.random.default_rng(2026)          # my own random numbers
sig_ll = 0.05                               # landmark-landmark noise [m]
Omega_ll = np.eye(2) / sig_ll**2            # its trust
Omega_b = np.array([[1 / sig_brg**2]])      # bearing-only trust (1x1)

def res_ll(ma, mb, z):
    # landmark-landmark: predicted offset (mb - ma) minus measured offset
    return (mb - ma) - z

def res_b(xi, m, z):
    # bearing-only: predicted bearing minus measured bearing
    d = m - xi[:2]
    return np.array([wrap(np.arctan2(d[1], d[0]) - xi[2] - z[0])])

def jac_b(xi, m):
    # bearing-only Jacobian = 2nd row (bearing row) of the range-bearing Jacobian
    Jp, Jm = jac_pl(xi, m)
    return Jp[1:2], Jm[1:2]

# ---------- cost and H, b with the new factors added ----------
def cost5(x, epp, epl, ell, eb):
    c = compute_cost(x, N, M, epp, epl)                 # Part 3 factors
    for a, b2, z, Om in ell:                            # + landmark-landmark
        e = res_ll(x[lm_slice(N, a)], x[lm_slice(N, b2)], z)
        c += 0.5 * e @ Om @ e
    for i, k, z, Om in eb:                              # + bearing-only
        e = res_b(x[pose_slice(i)], x[lm_slice(N, k)], z)
        c += 0.5 * e @ Om @ e
    return c

def linearize5(x, epp, epl, ell, eb):
    H, b = linearize(x, N, M, epp, epl)                 # Part 3 factors
    for a, b2, z, Om in ell:                            # landmark-landmark: J_a = -I, J_b = +I
        sa, sb = lm_slice(N, a), lm_slice(N, b2)
        e = res_ll(x[sa], x[sb], z)
        H[sa, sa] += Om
        H[sb, sb] += Om
        H[sa, sb] -= Om
        H[sb, sa] -= Om
        b[sa] -= Om @ e
        b[sb] += Om @ e
    for i, k, z, Om in eb:                              # bearing-only (same pattern as Part 3)
        si, sk = pose_slice(i), lm_slice(N, k)
        e = res_b(x[si], x[sk], z)
        Jp, Jm = jac_b(x[si], x[sk])
        H[si, si] += Jp.T @ Om @ Jp
        H[si, sk] += Jp.T @ Om @ Jm
        H[sk, si] += Jm.T @ Om @ Jp
        H[sk, sk] += Jm.T @ Om @ Jm
        b[si] += Jp.T @ Om @ e
        b[sk] += Jm.T @ Om @ e
    return H, b

# ---------- Schur complement: remove landmarks, solve poses, put landmarks back ----------
def schur_solve(A, b):
    # A = [[App, Apl], [Alp, All]]  (poses first, then landmarks)
    P = 3 * N
    App = A[:P, :P]
    Apl = A[:P, P:]
    All = A[P:, P:]
    bp = b[:P]
    bl = b[P:]
    All_inv = np.linalg.inv(All)                        # block diagonal -> cheap (2x2 blocks)
    S = App - Apl @ All_inv @ Apl.T                     # reduced POSE-ONLY system
    dxp = -np.linalg.solve(S, bp - Apl @ All_inv @ bl)  # pose update
    dxl = -All_inv @ (bl + Apl.T @ dxp)                 # landmark update (back-substitution)
    return np.concatenate([dxp, dxl])

# ---------- LM solver (same as Part 3 + new factors + 2 extra stop rules) ----------
def solve_lm5(x0, epp, epl, ell=[], eb=[], schur=False, max_iters=200):
    lam, w_prior = 1e-3, 1e6
    x = x0.copy()
    cost = cost5(x, epp, epl, ell, eb)
    hist = [cost]
    for it in range(max_iters):
        H, b = linearize5(x, epp, epl, ell, eb)
        H[:3, :3] += np.eye(3) * w_prior                # pin pose 0 (gauge)
        b[:3] += w_prior * (x[:3] - X_PRIOR0)
        A = H + lam * np.diag(np.diag(H) + 1e-12)       # LM damping
        if schur:
            dx = schur_solve(A, b)
        else:
            dx = -np.linalg.solve(A, b)
        dx[:3] = 0.0
        xt = x + dx
        for i in range(N):                              # wrap every yaw
            xt[3 * i + 2] = wrap(xt[3 * i + 2])
        ct = cost5(xt, epp, epl, ell, eb)
        if ct < cost:                                   # better -> accept
            imp = cost - ct
            x, cost = xt, ct
            lam = max(lam * 0.5, 1e-12)
            hist.append(cost)
            if np.linalg.norm(dx) < 1e-7 or imp < 1e-10 or imp < 1e-8 * cost:   # converged
                break
        else:                                           # worse -> reject, damp more
            lam = min(lam * 10, 1e12)
            hist.append(cost)
            if lam >= 1e6:                              # nothing helps any more -> stop
                break
    return x, hist

def pp_edge(i, j):
    # a new loop edge i -> j with fresh noise
    z = relative_pose(poses_gt[i], poses_gt[j]) + rng5.normal(0, [sig_odom_t, sig_odom_t, sig_odom_th])
    z[2] = wrap(z[2])
    return (i, j, z, Omega_pp)

# ---------- build the graphs ----------
edges_loop_sparse = [edges_loop[-1]]                    # only end -> start
edges_loop_dense = []
for step in [6, 12, 18]:
    for i in range(N - step):
        edges_loop_dense.append(pp_edge(i, i + step))
edges_loop_dense.append(edges_loop[-1])

edges_ring = []                                         # neighbours on the same blob
for blob in range(len(BLOBS_GT)):
    ids = list(np.where(lm_blob == blob)[0])            # 12 landmarks, in ring order
    for j in range(len(ids)):
        a, b2 = ids[j], ids[(j + 1) % len(ids)]         # j and next one (last -> first)
        z = (lms_gt[b2] - lms_gt[a]) + rng5.normal(0, sig_ll, 2)
        edges_ring.append((a, b2, z, Omega_ll))

print('loop edges: vanilla', len(edges_loop), '| sparse', len(edges_loop_sparse),
      '| dense', len(edges_loop_dense), '| ring edges', len(edges_ring))

# %%
# ---------- 5.1 solve every graph from the SAME start ----------
graphs = [
    ('vanilla',      edges_odom + edges_loop,       [],         False),
    ('sparse LC',    edges_odom + edges_loop_sparse, [],        False),
    ('dense LC',     edges_odom + edges_loop_dense, [],         False),
    ('ring edges',   edges_odom + edges_loop,       edges_ring, False),
    ('Schur',        edges_odom + edges_loop,       [],         True),
    ('dense + ring', edges_odom + edges_loop_dense, edges_ring, False),
]
results = {}
for name, epp, ell, use_schur in graphs:
    t0 = time.time()
    xs, hs = solve_lm5(x_init, epp, edges_pl, ell, [], use_schur)
    ate, lme = metrics(xs, N, M)
    results[name] = {'x': xs, 'hist': hs, 'ate': ate, 'lme': lme, 'iters': len(hs) - 1,
                     'c0': hs[0], 'c1': hs[-1], 't': time.time() - t0,
                     'nf': len(epp) + len(edges_pl) + len(ell)}

print('check: vanilla here == Part 4 answer ->', np.allclose(results['vanilla']['x'], x_opt, atol=1e-6))
print('check: Schur answer == normal answer ->', np.allclose(results['Schur']['x'], results['vanilla']['x'], atol=1e-6))
print()
print(f"{'graph':14s} {'factors':>7s} {'ATE [m]':>8s} {'lm RMSE [m]':>11s} {'iters':>5s} {'cost start':>10s} {'cost end':>9s} {'time [s]':>8s}")
for name in results:
    r = results[name]
    print(f"{name:14s} {r['nf']:7d} {r['ate']:8.3f} {r['lme']:11.3f} {r['iters']:5d} {r['c0']:10.0f} {r['c1']:9.1f} {r['t']:8.2f}")

fig, axes = plt.subplots(2, 3, figsize=(16, 10))
names = list(results)
for k in range(6):
    r = results[names[k]]
    plot_solution(r['x'], names[k] + f": ATE {r['ate']:.3f} m, lm RMSE {r['lme']:.3f} m", axes[k // 3][k % 3])
plt.tight_layout(); plt.show()

fig, axes = plt.subplots(1, 3, figsize=(16, 4))
axes[0].bar(names, [results[n]['ate'] for n in names]); axes[0].set_title('ATE [m]')
axes[1].bar(names, [results[n]['lme'] for n in names], color='tab:orange'); axes[1].set_title('landmark RMSE [m]')
for n in names:
    axes[2].semilogy(results[n]['hist'], 'o-', ms=3, label=n)
axes[2].set_title('LM cost per iteration'); axes[2].set_xlabel('iteration'); axes[2].legend(fontsize=8)
axes[0].tick_params(axis='x', rotation=30); axes[1].tick_params(axis='x', rotation=30)
plt.tight_layout(); plt.show()

# %% [markdown]
# **What the table says (5.1)** (vanilla: ATE 0.023 m, landmark RMSE 0.077 m)
# - **Sparse LC** (1 closure): much worse, ATE 0.132 m, RMSE 0.150 m (close to "no loop closure" in Part 4: 0.111 / 0.131).
#   One edge closes the gap but tells nothing about the middle of the loop.
# - **Dense LC** (73 closures): map better (RMSE 0.070 m), poses about the same (ATE 0.026 m, within noise).
#   After the loop is already closed well, more pose edges give little extra.
# - **Ring edges** (72 landmark–landmark edges): best single idea, ATE 0.021 m, RMSE 0.054 m (−30 %).
#   They make each blob a rigid shape; the poses gain too.
# - **Schur**: same answer exactly (checked). Only the way each step is solved changes: the 144 landmark unknowns are
#   removed and a 108×108 pose system is solved. Same speed here (small problem); huge win with thousands of landmarks.
# - **Dense + ring**: best map, RMSE 0.045 m (−42 %).
# - All converge in 5–7 iterations. Start/end costs can't be compared between graphs (different factors in the sum).
# - I added a relative stop rule; without it the ring graphs crawl with 1e-6 improvements until the iteration limit.

# %% [markdown]
# ## Task 5.2 — Bearing-only factors (camera)
# Keep only the bearing of each landmark measurement: $e=\mathrm{wrap}(\mathrm{atan2}(d_y,d_x)-\theta_i-\phi)$,
# Jacobian = bearing row, $\Omega=1/\sigma_\phi^2$. Poses start from the noisy odometry (same as before);
# landmarks start at a **chosen depth** along their first bearing (a camera does not measure distance).
#
# **Scale ratio** = sum of estimated landmark-to-landmark distances / sum of the true ones (1.0 = correct size).

# %%
# drop the range -> bearing only
edges_b_all = []
for i, k, z, Om in edges_pl:
    edges_b_all.append((i, k, np.array([z[1]]), Omega_b))

# how many poses saw each landmark?
views = np.zeros(M, int)
for i, k, z, Om in edges_b_all:
    views[k] += 1
well = views >= 2
print('landmarks seen from >= 2 poses:', well.sum(), '/', M, '-> the other', M - well.sum(), 'have NO depth info')

# a landmark seen once is only a ray -> it can slide anywhere -> keep only landmarks seen >= 2 times
edges_b = []
for e in edges_b_all:
    if well[e[1]]:
        edges_b.append(e)

def init_bearing_only(depth):
    x0 = x_init.copy()                       # same noisy poses as before
    pe = x0[:3 * N].reshape(N, 3)
    le = np.zeros((M, 2))
    done = np.zeros(M, bool)
    for i, k, z, Om in edges_b_all:          # first sighting: put it at 'depth' along the ray
        if not done[k]:
            ang = pe[i, 2] + z[0]
            le[k] = pe[i, :2] + depth * np.array([np.cos(ang), np.sin(ang)])
            done[k] = True
    x0[3 * N:] = le.ravel()
    return x0

def scale_ratio(x, mask):
    est = x[3 * N:].reshape(M, 2)[mask]
    true = lms_gt[mask]
    s_est, s_true = 0.0, 0.0
    for a in range(len(est)):                # every pair of landmarks
        for b2 in range(a + 1, len(est)):
            s_est += np.linalg.norm(est[a] - est[b2])
            s_true += np.linalg.norm(true[a] - true[b2])
    return s_est / s_true

def lm_rmse_mask(x, mask):
    est = x[3 * N:].reshape(M, 2)
    return np.sqrt(np.mean(np.sum((est[mask] - lms_gt[mask]) ** 2, 1)))

rows = []
rv = results['vanilla']
rows.append(('range-bearing (vanilla)', rv['ate'], lm_rmse_mask(rv['x'], well), scale_ratio(rv['x'], well), rv['iters'], rv['x']))
for depth in [2.0, 5.0, 10.0]:
    xb, hb = solve_lm5(init_bearing_only(depth), edges_odom + edges_loop, [], [], edges_b)
    rows.append((f'bearing-only, start depth {depth:g} m', metrics(xb, N, M)[0], lm_rmse_mask(xb, well),
                 scale_ratio(xb, well), len(hb) - 1, xb))
xb_nolc, hb_nolc = solve_lm5(init_bearing_only(5.0), edges_odom, [], [], edges_b)
rows.append(('bearing-only, no loop closure', metrics(xb_nolc, N, M)[0], lm_rmse_mask(xb_nolc, well),
             scale_ratio(xb_nolc, well), len(hb_nolc) - 1, xb_nolc))

x0b = init_bearing_only(5.0)
print('start guess (depth 5 m): ATE', round(metrics(x0b, N, M)[0], 3), 'm, lm RMSE', round(lm_rmse_mask(x0b, well), 3), 'm')
print('\n(landmark numbers over the', well.sum(), 'landmarks seen >= 2 times)')
print(f"{'graph':36s} {'ATE [m]':>8s} {'lm RMSE [m]':>11s} {'scale ratio':>11s} {'iters':>5s}")
for name, ate, lmw, sr, it, _ in rows:
    print(f"{name:36s} {ate:8.3f} {lmw:11.3f} {sr:11.3f} {it:5d}")

def plot_bo(x, title, ax):
    pe = x[:3 * N].reshape(N, 3)
    le = x[3 * N:].reshape(M, 2)
    ax.plot(np.r_[poses_gt[:, 0], poses_gt[0, 0]], np.r_[poses_gt[:, 1], poses_gt[0, 1]], 'g--', lw=2, label='GT')
    ax.plot(np.r_[pe[:, 0], pe[0, 0]], np.r_[pe[:, 1], pe[0, 1]], 'b-', lw=1.4, label='estimate')
    ax.scatter(lms_gt[well, 0], lms_gt[well, 1], s=14, c='g', marker='x', label='true landmarks')
    ax.scatter(le[well, 0], le[well, 1], s=10, c='k', label='estimated (seen >= 2x)')
    ax.set_aspect('equal'); ax.set_title(title, fontsize=11); ax.legend(fontsize=8)

fig, axes = plt.subplots(1, 3, figsize=(16, 5.2))
plot_bo(rows[0][5], 'range-bearing (vanilla)', axes[0])
plot_bo(rows[2][5], 'bearing-only (start depth 5 m)', axes[1])
plot_bo(xb_nolc, 'bearing-only, no loop closure', axes[2])
plt.tight_layout(); plt.show()

# %% [markdown]
# **What the table says (5.2)**
# - A camera alone gives **no scale** (a twice-bigger world seen from twice as far looks identical).
#   Here scale ≈ 1 (**0.998**) only because **wheel odometry is metric**: it fixes the distance between camera
#   positions, and triangulation turns that baseline into depth.
# - A landmark seen from **one pose** = a ray, not a point (zero information along the ray). In my first try those
#   flew off hundreds of metres, so only landmarks seen ≥ 2 times go into the camera graph (like real visual SLAM).
# - Bearing-only vs range-bearing: ATE 0.028 vs 0.023 m, landmark RMSE 0.134 vs 0.060 m → losing range costs ~2× in
#   map accuracy, only a little in pose accuracy (poses are held by odometry + loop closures).
# - No loop closure: ATE back up to 0.112 m (drift not removed); scale still ≈ 1 (0.995).
# - Start depth changes only the **speed**: 2 m / 5 m → 5–7 iterations, 10 m → 30 iterations; same final answer.
