"""Grid search kernels for the negotiated-congestion (PathFinder) router (board env: numba, nogil so the runner
heartbeat thread keeps talking during long searches).

State = (layer, y, x), flat index (l*ny + y)*nx + x. Moves: 8 in-plane neighbours (45 deg diagonals cost sqrt 2,
no corner cutting past cells the net may not use) and via moves l -> l+-1 at the same (y, x).

Cost of entering a cell:  step * (1 + hist) * dir_penalty + pres * conflicts
  conflicts = other nets' track cells inside the track-track kernel + other nets' vias inside the via-track kernel
A via move costs via_cost * (1 + hist) + pres * via conflicts (tracks inside the via-track kernel on every layer,
vias inside the via-via kernel). With pres -> large and hist accumulating on overused cells, nets negotiate
until no cell is in conflict (McMurchie & Ebeling).
"""
import math

import numba as nb
import numpy as np

SQ2 = math.sqrt(2.0)
DY = np.array([0, 0, 1, -1, 1, 1, -1, -1], np.int64)
DX = np.array([1, -1, 0, 0, 1, -1, 1, -1], np.int64)


@nb.njit(cache=True, nogil=True)
def _usable(m, ni):
    return m == -1 or m == ni


@nb.njit(cache=True, nogil=True)
def track_conf(l, y, x, ny, nx, occT, occV, kT, kVT):
    c = 0
    for k in range(kT.shape[0]):
        yy = y + kT[k, 0]; xx = x + kT[k, 1]
        if 0 <= yy < ny and 0 <= xx < nx:
            c += occT[l, yy, xx]
    for k in range(kVT.shape[0]):
        yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
        if 0 <= yy < ny and 0 <= xx < nx:
            c += occV[yy, xx]
    return c


@nb.njit(cache=True, nogil=True)
def via_conf(y, x, L, ny, nx, occT, occV, kVT, kVV):
    c = 0
    for k in range(kVT.shape[0]):
        yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
        if 0 <= yy < ny and 0 <= xx < nx:
            for l in range(L):
                c += occT[l, yy, xx]
    for k in range(kVV.shape[0]):
        yy = y + kVV[k, 0]; xx = x + kVV[k, 1]
        if 0 <= yy < ny and 0 <= xx < nx:
            c += occV[yy, xx]
    return c


@nb.njit(cache=True, nogil=True)
def _push(hk, hv, n, key, val):
    if n >= hk.shape[0]:
        nk = np.empty(hk.shape[0] * 2, np.float64); nv = np.empty(hk.shape[0] * 2, np.int64)
        nk[:n] = hk[:n]; nv[:n] = hv[:n]
        hk = nk; hv = nv
    i = n
    hk[i] = key; hv[i] = val
    while i > 0:
        p = (i - 1) >> 1
        if hk[p] <= hk[i]:
            break
        tk = hk[p]; hk[p] = hk[i]; hk[i] = tk
        tv = hv[p]; hv[p] = hv[i]; hv[i] = tv
        i = p
    return hk, hv, n + 1


@nb.njit(cache=True, nogil=True)
def _pop(hk, hv, n):
    key = hk[0]; val = hv[0]
    n -= 1
    hk[0] = hk[n]; hv[0] = hv[n]
    i = 0
    while True:
        a = 2 * i + 1
        if a >= n:
            break
        b = a + 1
        c = a if (b >= n or hk[a] <= hk[b]) else b
        if hk[i] <= hk[c]:
            break
        tk = hk[c]; hk[c] = hk[i]; hk[i] = tk
        tv = hv[c]; hv[c] = hv[i]; hv[i] = tv
        i = c
    return key, val, n


@nb.njit(cache=True, nogil=True)
def search(mask, vmask, ni, src, tgt, win, tb, pressT, pressV, hist, pres, via_cost, dirs, dirpen,
           dist, prev, vis, bendpen, ownV, kHH, hh_back):
    """A* from all src cells to the first tgt cell (tgt: uint8 flat). Returns (path, window_touched): the path
    (flat indices, source first) or an empty array, and whether the search was cut by the window.
    dist/prev are persistent scratch arrays (reset on exit); vis is scratch.
    Same-net hole-to-hole: a via may not sit inside kHH of the net's earlier vias (ownV) nor of a layer change
    within the last hh_back steps of the current path."""
    L, ny, nx = mask.shape
    y0, y1, x0, x1 = win[0], win[1], win[2], win[3]
    ty0, ty1, tx0, tx1 = tb[0], tb[1], tb[2], tb[3]
    hk = np.empty(1 << 14, np.float64); hv = np.empty(1 << 14, np.int64)
    n = 0
    nvis = 0
    for s in src:
        if dist[s] > 0.0:      # not queued yet: distances are never negative
            dist[s] = 0.0; prev[s] = -1
            if nvis >= vis.shape[0]:
                nv2 = np.empty(vis.shape[0] * 2, np.int64); nv2[:nvis] = vis[:nvis]; vis = nv2
            vis[nvis] = s; nvis += 1
            hk, hv, n = _push(hk, hv, n, 0.0, s)
    found = -1
    touched = False
    while n > 0:
        f, u, n = _pop(hk, hv, n)
        x = u % nx; t = u // nx; y = t % ny; l = t // ny
        du = dist[u]
        # lazy deletion: f = g + h; skip stale
        hx = max(tx0 - x, 0, x - tx1); hy = max(ty0 - y, 0, y - ty1)
        h = max(hx, hy) + (SQ2 - 1.0) * min(hx, hy)
        if f > du + h + 1e-9:
            continue
        if tgt[u]:
            found = u
            break
        pu = prev[u]
        iny = 9; inx = 9
        if pu >= 0:
            pxx = pu % nx; pt = pu // nx
            if pt // ny == l:
                iny = y - pt % ny; inx = x - pxx
        for k in range(8):
            yy = y + DY[k]; xx = x + DX[k]
            if yy < y0 or yy > y1 or xx < x0 or xx > x1:
                if 0 <= yy < ny and 0 <= xx < nx:
                    touched = True
                continue
            if not _usable(mask[l, yy, xx], ni):
                continue
            diag = k >= 4
            if diag and (not _usable(mask[l, yy, x], ni) or not _usable(mask[l, y, xx], ni)):
                continue
            step = SQ2 if diag else 1.0
            pen = 1.0
            if dirs[l] == 1:      # horizontal preferred
                if DX[k] == 0:
                    pen = 1.0 + dirpen
                elif diag:
                    pen = 1.0 + 0.5 * dirpen
            elif dirs[l] == 2:    # vertical preferred
                if DY[k] == 0:
                    pen = 1.0 + dirpen
                elif diag:
                    pen = 1.0 + 0.5 * dirpen
            v = (l * ny + yy) * nx + xx
            bp = bendpen if (iny != 9 and (iny != DY[k] or inx != DX[k])) else 0.0
            c = du + bp + step * (1.0 + hist[l, yy, xx]) * pen + pres * pressT[l, yy, xx]
            if c < dist[v] - 1e-12:
                if dist[v] == np.inf:
                    if nvis >= vis.shape[0]:
                        nv2 = np.empty(vis.shape[0] * 2, np.int64); nv2[:nvis] = vis[:nvis]; vis = nv2
                    vis[nvis] = v; nvis += 1
                dist[v] = c; prev[v] = u
                hx2 = max(tx0 - xx, 0, xx - tx1); hy2 = max(ty0 - yy, 0, yy - ty1)
                hk, hv, n = _push(hk, hv, n, c + max(hx2, hy2) + (SQ2 - 1.0) * min(hx2, hy2), v)
        if L > 1 and _usable(vmask[y, x], ni) and _hh_ok(y, x, u, ownV, kHH, hh_back, prev, nx, ny):
            vc = -1.0
            for dl in (-1, 1):
                ll = l + dl
                if ll < 0 or ll >= L:
                    continue
                if not _usable(mask[ll, y, x], ni):
                    continue
                if vc < 0:
                    vc = via_cost + pres * pressV[y, x]
                v = (ll * ny + y) * nx + x
                c = du + vc * (1.0 + hist[ll, y, x])
                if c < dist[v] - 1e-12:
                    if dist[v] == np.inf:
                        if nvis >= vis.shape[0]:
                            nv2 = np.empty(vis.shape[0] * 2, np.int64); nv2[:nvis] = vis[:nvis]; vis = nv2
                        vis[nvis] = v; nvis += 1
                    dist[v] = c; prev[v] = u
                    hk, hv, n = _push(hk, hv, n, c + h, v)
    path = np.empty(0, np.int64)
    if found >= 0:
        cnt = 0
        u = found
        while u >= 0:
            cnt += 1; u = prev[u]
        path = np.empty(cnt, np.int64)
        u = found
        for i in range(cnt - 1, -1, -1):
            path[i] = u; u = prev[u]
    for i in range(nvis):
        dist[vis[i]] = np.inf; prev[vis[i]] = -1
    return path, touched


@nb.njit(cache=True, nogil=True)
def _hh_ok(y, x, u, ownV, kHH, hh_back, prev, nx, ny):
    for k in range(kHH.shape[0]):
        dy = kHH[k, 0]; dx = kHH[k, 1]
        if dy == 0 and dx == 0:
            continue                  # stacking on an existing own via is the same hole
        yy = y + dy; xx = x + dx
        if 0 <= yy < ny and 0 <= xx < nx and ownV[yy, xx] > 0:
            return False
    # layer changes earlier on this path
    c = u
    for _ in range(hh_back):
        pc = prev[c]
        if pc < 0:
            break
        cx = c % nx; ct = c // nx
        px = pc % nx; pt = pc // nx
        if ct // ny != pt // ny:          # layer change at (py, px)
            py = pt % ny
            if not (py == y and px == x):
                d2 = (py - y) * (py - y) + (px - x) * (px - x)
                for k in range(kHH.shape[0]):
                    if kHH[k, 0] == py - y and kHH[k, 1] == px - x:
                        return False
        c = pc
    return True


@nb.njit(cache=True, nogil=True)
def add_net(cells, vias, occT, occV, sign):
    """Add (sign=+1) or remove (-1) a net's track cells (flat) and via cells (y*nx+x) to the occupancy."""
    L, ny, nx = occT.shape
    for f in cells:
        x = f % nx; t = f // nx
        occT[t // ny, t % ny, x] += sign
    for f in vias:
        occV[f // nx, f % nx] += sign


@nb.njit(cache=True, nogil=True)
def add_press(cells, vias, pressT, pressV, kT, kVT, kVV, sign):
    """Maintain pressT[l,y,x] (= other nets' track cells in kT + vias in kVT around a cell: the conflicts a
    track entering it would have) and pressV[y,x] (tracks in kVT on any layer + vias in kVV)."""
    L, ny, nx = pressT.shape
    for f in cells:
        x = f % nx; t = f // nx; y = t % ny; l = t // ny
        for k in range(kT.shape[0]):
            yy = y + kT[k, 0]; xx = x + kT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                pressT[l, yy, xx] += sign
        for k in range(kVT.shape[0]):
            yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                pressV[yy, xx] += sign
    for f in vias:
        y = f // nx; x = f % nx
        for k in range(kVT.shape[0]):
            yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                for l in range(L):
                    pressT[l, yy, xx] += sign
        for k in range(kVV.shape[0]):
            yy = y + kVV[k, 0]; xx = x + kVV[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                pressV[yy, xx] += sign


@nb.njit(cache=True, nogil=True)
def net_conflicts(cells, vias, occT, occV, ownT, ownV, kT, kVT, kVV):
    """Conflicts of one net against all others. Returns per-cell conflict counts (cells) and per-via counts."""
    L, ny, nx = occT.shape
    for f in cells:
        x = f % nx; t = f // nx
        ownT[t // ny, t % ny, x] += 1
    for f in vias:
        ownV[f // nx, f % nx] += 1
    cc = np.zeros(cells.shape[0], np.int64)
    for i in range(cells.shape[0]):
        f = cells[i]
        x = f % nx; t = f // nx; y = t % ny; l = t // ny
        c = 0
        for k in range(kT.shape[0]):
            yy = y + kT[k, 0]; xx = x + kT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                c += occT[l, yy, xx] - ownT[l, yy, xx]
        for k in range(kVT.shape[0]):
            yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                c += occV[yy, xx] - ownV[yy, xx]
        cc[i] = c
    vc = np.zeros(vias.shape[0], np.int64)
    for i in range(vias.shape[0]):
        y = vias[i] // nx; x = vias[i] % nx
        c = 0
        for k in range(kVT.shape[0]):
            yy = y + kVT[k, 0]; xx = x + kVT[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                for l in range(L):
                    c += occT[l, yy, xx] - ownT[l, yy, xx]
        for k in range(kVV.shape[0]):
            yy = y + kVV[k, 0]; xx = x + kVV[k, 1]
            if 0 <= yy < ny and 0 <= xx < nx:
                c += occV[yy, xx] - ownV[yy, xx]
        vc[i] = c
    for f in cells:
        x = f % nx; t = f // nx
        ownT[t // ny, t % ny, x] -= 1
    for f in vias:
        ownV[f // nx, f % nx] -= 1
    return cc, vc
