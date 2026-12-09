#!/usr/bin/env python3
"""맵(.yaml)만으로 폐루프 레이스라인 자동 생성 (수동 클릭 불필요)

사용: python3 scripts/race/raceline.py MAP.yaml OUT.csv [X Y YAW] [--clear 0.30] [--kmax 1.3]
  X Y YAW : 출발 pose(map 좌표). 진행 방향 = YAW 방향. 생략 시 0 0 0
결과: OUT.csv (x,y), OUT.png (오버레이: 파랑=추출 루프, 빨강=레이스라인)

1) 출발점에서 진행방향 수직선으로 트랙을 자르고, 벽거리 비용 최소경로로 루프 추출
2) 벽거리 >= clear(불가능한 좁은 곳은 중앙), 곡률 <= kmax 조건에서 길이 최소화(인코스)
"""
import os
import math
import time
import argparse
import sys
import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.interpolate import CubicSpline
from skimage.graph import MCP_Geometric

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class GridMap:
    def __init__(self, yml, traj=None, drop_blobs=False, unknown_free=False):
        y = yaml.safe_load(open(yml))
        p = y['image']
        if not os.path.isabs(p):
            p = os.path.join(os.path.dirname(os.path.abspath(yml)), p)
        img = np.array(Image.open(p).convert('L')).astype(np.float32)
        if int(y.get('negate', 0)):
            img = 255 - img
        self.img = img.astype(np.uint8)
        self.res = float(y['resolution'])
        self.ox, self.oy = float(y['origin'][0]), float(y['origin'][1])
        self.H, self.W = img.shape
        occ_p = (255 - img) / 255.0
        self.occ = occ_p > float(y.get('occupied_thresh', 0.65))
        self.blobs = np.zeros_like(self.occ)
        if drop_blobs:
            # 독립된 작은 점유 덩어리(장애물 박스) 제거 -> 레이스라인은 트랙 기준, 회피는 주행 플래너가
            lab, nl = ndimage.label(ndimage.binary_dilation(self.occ, iterations=1), structure=np.ones((3, 3)))
            for i, sl in enumerate(ndimage.find_objects(lab), 1):
                h = (sl[0].stop - sl[0].start) * self.res
                w = (sl[1].stop - sl[1].start) * self.res
                if math.hypot(h, w) < 1.4:
                    self.blobs[sl] |= (lab[sl] == i) & self.occ[sl]
            self.occ &= ~self.blobs
            img = img.copy()
            img[self.blobs] = 254
        free = occ_p < min(float(y.get('free_thresh', 0.25)), 0.1)   # 흰색만 free(205=미관측 제외)
        # 작은 unknown 구멍(매핑 잡음)은 free로 메움, 벽(occupied)은 유지
        free = ndimage.binary_closing(free, iterations=2) & ~self.occ
        # 미관측(unknown) 영역 중 경계 대부분이 free 인 것(트랙 바닥 관측 누락)은 free 로
        # (지도 외곽에 닿거나 벽으로 둘러싸인 섬 내부는 유지)
        unk = ~free & ~self.occ
        lab, nl = ndimage.label(unk, structure=np.ones((3, 3)))
        if nl:
            border = np.zeros_like(unk)
            border[0, :] = border[-1, :] = border[:, 0] = border[:, -1] = True
            touch = np.unique(lab[border & unk])
            ring_free = ndimage.sum(ndimage.binary_dilation(free, np.ones((3, 3))) & unk, lab, np.arange(1, nl + 1))
            ring_occ = ndimage.sum(ndimage.binary_dilation(self.occ, np.ones((3, 3))) & unk, lab, np.arange(1, nl + 1))
            for i in range(1, nl + 1):
                if i in touch:
                    continue
                if ring_free[i - 1] > 3 * ring_occ[i - 1]:
                    free |= lab == i
        free &= ~self.occ
        if traj is not None and len(traj):
            # 매핑 주행 궤적: 차체가 지나간 띠는 free 확정, 그 주변 0.6m 미관측도 free
            tr_mask = np.zeros_like(free)
            # 리셋(Ctrl+R) 등 순간이동 구간은 잇지 않음(벽을 가로지르는 띠 방지)
            cut = np.where(np.hypot(*np.diff(traj, axis=0).T) > 0.3)[0] + 1
            segs = [s for s in np.split(np.asarray(traj), cut) if len(s) >= 2]
            Q = np.vstack([resample_open(s, 0.02) for s in segs]) if segs else np.asarray(traj)
            rr, cc = self.rc(Q)
            rr = np.clip(np.round(rr).astype(int), 0, self.H - 1)
            cc = np.clip(np.round(cc).astype(int), 0, self.W - 1)
            tr_mask[rr, cc] = True
            near = ndimage.distance_transform_edt(~tr_mask) * self.res
            free |= (near <= 0.6) & ~self.occ & (self.img > 100)
            free |= near <= 0.08
        if unknown_free:
            # 주행용: 실제 점유(벽) 셀만 장애물, 미관측은 바닥으로 간주(박스 그늘/내부 등)
            free = ~self.occ
        self.free = free
        self.dist = ndimage.distance_transform_edt(free) * self.res
        dsm = ndimage.gaussian_filter(self.dist, 1.0)
        self.gr, self.gc = np.gradient(dsm)

    def rc(self, P):
        P = np.atleast_2d(P)
        return self.H - 0.5 - (P[:, 1] - self.oy) / self.res, (P[:, 0] - self.ox) / self.res - 0.5

    def xy(self, r, c):
        return np.stack([(np.asarray(c) + 0.5) * self.res + self.ox,
                         (self.H - 0.5 - np.asarray(r)) * self.res + self.oy], -1)

    def samp(self, A, P, order=1):
        r, c = self.rc(P)
        return ndimage.map_coordinates(A, [r, c], order=order, mode='constant', cval=0.0)

    def clear(self, P):
        return self.samp(self.dist, P)

    def grad(self, P):
        g = np.stack([self.samp(self.gc, P), -self.samp(self.gr, P)], 1)
        return g / np.maximum(np.hypot(g[:, 0], g[:, 1]), 1e-9)[:, None]


def resample_open(P, step):
    d = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    t = np.arange(0, d[-1], step)
    return np.stack([np.interp(t, d, P[:, 0]), np.interp(t, d, P[:, 1])], 1)


def resample(P, step=None, n=None):
    Q = np.vstack([P, P[:1]])
    seg = np.hypot(*np.diff(Q, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-6])
    Q = Q[keep]
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(Q, axis=0).T))])
    L = s[-1]
    if n is None:
        n = max(8, int(round(L / step)))
    Q[-1] = Q[0]
    cs = CubicSpline(s, Q, bc_type='periodic')
    return cs(np.linspace(0, L, n, endpoint=False)), L


def curvature(P):
    d1 = (np.roll(P, -1, 0) - np.roll(P, 1, 0)) / 2
    d2 = np.roll(P, -1, 0) - 2 * P + np.roll(P, 1, 0)
    num = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    return num / np.maximum(np.hypot(d1[:, 0], d1[:, 1]) ** 3, 1e-9)


def cut_line(m, x0, y0, yaw0, lmax=6.0):
    """출발점에서 진행방향 수직으로 양쪽 벽까지 → (절단 점들, 양쪽 다 벽에 닿았는지)"""
    t = np.array([math.cos(yaw0), math.sin(yaw0)])
    nv = np.array([-t[1], t[0]])
    p0 = np.array([x0, y0])
    cut, hit = [], 0
    for sg in (1, -1):
        for l in np.arange(0, lmax, m.res / 2):
            q = p0 + sg * nv * l
            if m.clear(q[None])[0] <= 0.0:
                hit += 1
                break
            cut.append(q)
    return np.array(cut), hit == 2


def _cross_count(A, B, T):
    """선분 AB 와 폴리라인 T 의 교차 수"""
    P, Q = T[:-1], T[1:]
    d = B - A
    e = Q - P
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    ok = np.abs(den) > 1e-12
    w = P - A
    u = np.where(ok, (w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]) / np.where(ok, den, 1), -1)
    v = np.where(ok, (w[:, 0] * d[1] - w[:, 1] * d[0]) / np.where(ok, den, 1), -1)
    return int(np.sum(ok & (u >= 0) & (u <= 1) & (v >= 0) & (v < 1)))


def start_candidates(m, x0, y0, yaw0, traj, step=0.25):
    """루프 추출에 쓸 출발선 후보. 먼저 출발 pose, 그다음 매핑 궤적을 따라 출발점에서 가까운 순(앞뒤 번갈아).
    출발선이 섬(안쪽 벽)을 못 맞히고 방 양쪽 벽까지 가면 트랙이 두 쪽으로 갈려 루프가 안 닫힌다(2026-11-25 실차 지도)
    → 궤적이 있으면 '출발선이 매핑 궤적과 딱 한 번 교차 + 양쪽 벽에 닿음'인 후보만 쓴다."""
    yield (x0, y0, yaw0)
    if traj is None or len(traj) < 10 or traj.shape[1] < 3:
        return
    T = np.asarray(traj, float)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(T[:, :2], axis=0).T))])
    L = s[-1]
    k0 = int(np.argmin(np.hypot(T[:, 0] - x0, T[:, 1] - y0)))
    for dl in np.arange(step, L / 2, step):
        for sg in (-1, 1):                       # 뒤(이미 지나온 쪽) 먼저: 매핑 끝 자세 바로 뒤가 보통 직선
            j = int(np.argmin(np.abs(s - ((s[k0] + sg * dl) % L))))
            x, y = T[j, 0], T[j, 1]
            yaw = math.atan2(T[min(j + 3, len(T) - 1), 1] - T[max(j - 3, 0), 1],
                             T[min(j + 3, len(T) - 1), 0] - T[max(j - 3, 0), 0])
            cut, both = cut_line(m, x, y, yaw)
            if not both or len(cut) < 2:
                continue
            a = cut[np.argmax(cut @ np.array([-math.sin(yaw), math.cos(yaw)]))]
            b = cut[np.argmin(cut @ np.array([-math.sin(yaw), math.cos(yaw)]))]
            if _cross_count(a, b, T[:, :2]) == 1:
                yield (x, y, yaw)


def auto_poses(m, k=12, max_cut=3.0):
    """출발 pose 없이(제공 지도, 매핑 궤적 없음) 루프 추출용 출발선 후보를 지도에서 고른다.
    트랙 중앙(벽 거리 능선)의 점마다 24방향으로 수직 절단선을 그어 가장 짧게 양쪽 벽에 닿는 방향 = 트랙 진행 방향.
    진행 방향의 앞/뒤(±180°)는 여기서 정하지 않는다(주행 노드가 출발 순간 차 방향에 맞춰 뒤집음)."""
    D = m.dist
    w = max(3, int(round(0.3 / m.res)) | 1)
    ridge = (D >= ndimage.maximum_filter(D, size=w) - 1e-9) & (D >= 0.3)
    rr, cc = np.nonzero(ridge)
    if not len(rr):
        return
    order = np.random.default_rng(0).permutation(len(rr))
    n = 0
    for j in order[:200]:
        x, y = m.xy(rr[j], cc[j])
        best = None
        for yaw in np.arange(0, math.pi, math.pi / 24):
            cut, both = cut_line(m, x, y, yaw, lmax=max_cut)
            if both and (best is None or len(cut) < best[0]):
                best = (len(cut), yaw)
        if best is None or best[0] * m.res / 2 > max_cut:
            continue
        yield (float(x), float(y), float(best[1]))
        n += 1
        if n >= k:
            return


def extract_loop(m, x0, y0, yaw0, c_min):
    """출발선 절단 + 최소비용 경로로 트랙 한 바퀴 추출 (진행방향 순서)"""
    t = np.array([math.cos(yaw0), math.sin(yaw0)])
    nv = np.array([-t[1], t[0]])
    p0 = np.array([x0, y0])
    if m.clear(p0[None])[0] < 0.05:
        raise RuntimeError('출발점이 free 영역이 아님')
    passable = m.dist >= c_min
    cost = np.where(passable, 1.0 + 0.5 / np.maximum(m.dist, 0.05), np.inf)
    cut = list(cut_line(m, x0, y0, yaw0)[0])
    r, c = m.rc(np.array(cut))
    r = np.round(r).astype(int)
    c = np.round(c).astype(int)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            cost[np.clip(r + dr, 0, m.H - 1), np.clip(c + dc, 0, m.W - 1)] = np.inf

    def seed(sg):
        for l in np.arange(0.15, 1.5, m.res):
            for lat in (0.0, 0.1, -0.1, 0.2, -0.2, 0.3, -0.3):
                q = p0 + sg * t * l + nv * lat
                rq, cq = m.rc(q[None])
                rq, cq = int(round(rq[0])), int(round(cq[0]))
                if np.isfinite(cost[rq, cq]):
                    return rq, cq
        raise RuntimeError('출발점 주변 통과 가능 셀 없음')
    s_front = seed(1)
    s_back = seed(-1)
    mcp = MCP_Geometric(cost, fully_connected=True)
    acc, _ = mcp.find_costs([s_front], [s_back])
    if not np.isfinite(acc[s_back]):
        raise RuntimeError('루프가 닫히지 않음')
    path = np.array(mcp.traceback(s_back))
    return m.xy(path[:, 0], path[:, 1])


def deseam(m, P, p0, c_min, half=1.2):
    """추출 루프는 출발점을 반드시 지나므로 출발 위치가 중앙에서 벗어나 있으면 꺾임(S자)이 생김.
    출발점 앞뒤 half(m) 구간을 지우고 주기 스플라인으로 다시 이음. 여유(c_min) 위반 시 원본 유지"""
    Q, _ = resample(P, step=0.05)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(np.vstack([Q, Q[:1]]), axis=0).T))])
    L = s[-1]
    i0 = int(np.argmin(np.hypot(Q[:, 0] - p0[0], Q[:, 1] - p0[1])))
    ds = (s[:-1] - s[i0] + L / 2) % L - L / 2           # 출발점 기준 부호 있는 거리
    keep = np.abs(ds) > half
    if keep.sum() < 10:
        return P
    order = np.argsort(np.where(keep, (s[:-1] - s[i0]) % L, np.inf))[:keep.sum()]
    sk = (s[:-1][order] - s[i0]) % L
    cs = CubicSpline(np.concatenate([sk, [sk[0] + L]]), np.vstack([Q[order], Q[order][:1]]), bc_type='periodic')
    R = cs(np.sort(np.arange(sk[0], sk[0] + L, 0.05)))
    if m.clear(R).min() < c_min:
        return P
    return R


def normals(P):
    t = np.roll(P, -1, 0) - np.roll(P, 1, 0)
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    return np.stack([-t[:, 1], t[:, 0]], 1)


def bounds(m, P, N, clear, lmax=1.5, step=0.02):
    """법선 방향 오프셋 a 중 clearance>=clear 인 구간 (0 포함 구간, 없으면 가장 넓은 쪽 근처)"""
    ls = np.arange(-lmax, lmax + 1e-9, step)
    Q = P[:, None, :] + N[:, None, :] * ls[None, :, None]
    c = m.clear(Q.reshape(-1, 2)).reshape(len(P), len(ls))
    i0 = len(ls) // 2
    lb = np.zeros(len(P)); ub = np.zeros(len(P))
    for i in range(len(P)):
        ok = c[i] >= clear
        if not ok[i0]:
            # 기준점이 조건 위반: clearance 최대 지점 쪽으로 (좁은 틈이면 중앙)
            j = int(np.argmax(np.where(np.abs(ls) < 0.5, c[i], -1)))
            if not ok[j]:
                lb[i] = ub[i] = ls[j]
                continue
            i_c = j
        else:
            i_c = i0
        lo = i_c
        while lo > 0 and ok[lo - 1]:
            lo -= 1
        hi = i_c
        while hi < len(ls) - 1 and ok[hi + 1]:
            hi += 1
        lb[i], ub[i] = ls[lo], ls[hi]
    return lb, ub


def taut(m, P0, clear, ds=0.1):
    """벽거리 clear 를 지키는 팽팽한(최단) 루프 - 곡률 무시"""
    Q, _ = resample(ndimage.gaussian_filter1d(P0, 4, axis=0, mode='wrap'), step=0.4)
    for dsl, iters in ((0.4, 800), (0.2, 800), (ds, 600)):
        Q, _ = resample(Q, step=dsl)
        for it in range(iters):
            lap = np.roll(Q, 1, 0) + np.roll(Q, -1, 0) - 2 * Q
            Q = Q + 0.3 * lap
            for _ in range(2):
                d = m.clear(Q)
                bad = d < clear
                if not bad.any():
                    break
                Q[bad] += np.minimum(clear - d[bad], 0.04)[:, None] * m.grad(Q[bad])
            if it % 40 == 39:
                Q, _ = resample(Q, n=len(Q))
    return resample(Q, step=ds)[0]


def solve_offsets(Rf, N, lb, ub, wc):
    """min sum|p_i+1 - p_i|^2 + sum wc_i |p_i+1 - 2p_i + p_i-1|^2, p_i = r_i + a_i n_i, lb<=a<=ub"""
    from scipy.sparse import coo_matrix
    from scipy.optimize import minimize
    n = len(Rf)
    I = np.arange(n)
    rows, cols, vals, b = [], [], [], []
    r0 = 0
    for k in range(2):           # 1차 차분 (길이)
        rows += [r0 + I, r0 + I]
        cols += [(I + 1) % n, I]
        vals += [N[(I + 1) % n, k], -N[I, k]]
        b.append(-(Rf[(I + 1) % n, k] - Rf[I, k]))
        r0 += n
    sw = np.sqrt(wc)
    for k in range(2):           # 2차 차분 (곡률)
        rows += [r0 + I, r0 + I, r0 + I]
        cols += [(I + 1) % n, I, (I - 1) % n]
        vals += [sw * N[(I + 1) % n, k], -2 * sw * N[I, k], sw * N[(I - 1) % n, k]]
        b.append(-sw * (Rf[(I + 1) % n, k] - 2 * Rf[I, k] + Rf[(I - 1) % n, k]))
        r0 += n
    A = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                   shape=(r0, n)).tocsr()
    b = np.concatenate(b)
    At = A.T.tocsr()

    def f(a):
        e = A @ a - b
        return float(e @ e), 2 * (At @ e)
    a0 = np.clip(np.zeros(n), lb, ub)
    res = minimize(f, a0, jac=True, method='L-BFGS-B', bounds=list(zip(lb, ub)),
                   options={'maxiter': 5000, 'ftol': 1e-12, 'gtol': 1e-8})
    return res.x


def optimize(m, P0, clear, kmax, verbose=True, ds=0.1):
    T = taut(m, P0, clear, ds)
    Lt = float(np.sum(np.hypot(*np.diff(np.vstack([T, T[:1]]), axis=0).T)))
    # 기준선 = 최단선 그대로(벽여유 만족), 법선만 평활 -> 장애물 모서리에서도 경계가 일관됨
    C, _ = resample(ndimage.gaussian_filter1d(T, 0.1 / ds, axis=0, mode='wrap'), step=ds)
    N = normals(ndimage.gaussian_filter1d(C, 0.4 / ds, axis=0, mode='wrap'))
    lb, ub = bounds(m, C, N, clear)
    eps = 1e-3
    ub = np.maximum(ub, lb + eps)
    if verbose:
        print(f'  최단선(곡률 무시) {Lt:.2f}m, 기준선 {len(C)}점')
    wc = np.full(len(C), (0.3 / ds) ** 2)
    for rep in range(25):
        a = solve_offsets(C, N, lb, ub, wc)
        Q = C + N * a[:, None]
        k = ndimage.uniform_filter1d(np.abs(curvature(Q)), 3, mode='wrap')
        bad = k > kmax * 0.92
        if not bad.any():
            break
        grow = ndimage.binary_dilation(bad, iterations=int(0.6 / ds))
        wc[grow] *= 1.8
    Q2, L = resample(Q, step=0.05)
    k2 = ndimage.uniform_filter1d(np.abs(curvature(Q2)), 3, mode='wrap')
    dmin = float(m.clear(Q2).min())
    if verbose:
        print(f'  곡률제한 결과: 길이 {L:6.2f}m  최대곡률 {k2.max():.2f}  최소벽거리 {dmin:.2f}m  (재가중 {rep})')
    return Q2, L, float(k2.max()), dmin


BODY_OFF = (-0.12, -0.06, 0.0, 0.06, 0.12)
K_ACCEPT = 1.7          # 이 이하 곡률이면 QP 결과 채택(차량 한계 1.79)
STATIC_BIAS = 0.03


def hybrid_reference(m, x0, y0, yaw0, kprim, c_hard=0.165, c_soft=0.32, max_time=40.0, verbose=True):
    """전역 Hybrid A*: 최소 회전반경(1/kprim)을 지키는 루프 한 바퀴(길이+근접벌점 최소)"""
    import hybrid_astar
    D = m.dist - STATIC_BIAS
    t = np.array([math.cos(yaw0), math.sin(yaw0)])
    nv = np.array([-t[1], t[0]])
    p0 = np.array([x0, y0])
    pc = p0 - 0.25 * t
    # 절단선(출발점 뒤 0.25m) 래스터
    cut = np.zeros_like(m.free)
    for sg in (1, -1):
        for l in np.arange(0, 6.0, m.res / 2):
            q = pc + sg * nv * l
            r, c = m.rc(q[None])
            r, c = int(round(r[0])), int(round(c[0]))
            if not (0 <= r < m.H and 0 <= c < m.W) or D[r, c] <= -STATIC_BIAS + 1e-6:
                break
            cut[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2] = True
    goal = (p0[0] - 0.5 * t[0], p0[1] - 0.5 * t[1], yaw0)
    # 휴리스틱: 목표에서 루프 방향 거리(절단선 막음)
    cost = np.where((D >= 0.12) & ~cut, 1.0, np.inf)
    gr, gc = m.rc(np.array(goal[:2])[None])
    gr, gc = int(round(gr[0])), int(round(gc[0]))
    if not np.isfinite(cost[gr, gc]):
        raise RuntimeError('목표점 통과 불가')
    acc, _ = MCP_Geometric(cost, fully_connected=True).find_costs([(gr, gc)])
    acc = acc * m.res

    def look(A, Q):
        r = np.floor(m.H - (Q[:, 1] - m.oy) / m.res).astype(int)
        c = np.floor((Q[:, 0] - m.ox) / m.res).astype(int)
        ins = (r >= 0) & (r < m.H) & (c >= 0) & (c < m.W)
        out = np.full(len(Q), -1.0 if A is D else np.inf)
        out[ins] = A[r[ins], c[ins]]
        return out

    def body(P, H):
        u = np.stack([np.cos(H), np.sin(H)], 1)
        cmin = np.full(len(P), 9.0)
        for off in BODY_OFF:
            cmin = np.minimum(cmin, look(D, P + off * u))
        return cmin

    def h_fn(x, y):
        v = look(acc, np.array([[x, y]]))[0]
        return v if np.isfinite(v) else 1e6

    path, nexp = hybrid_astar.plan_loop(
        lambda P, H: body(P, H) >= c_hard, (x0, y0, yaw0), goal, h_fn,
        curvs=(-kprim, -kprim / 2, 0.0, kprim / 2, kprim), step=0.2,
        cost_fn=lambda P, H: 3.0 * (np.maximum(0, c_soft - body(P, H)) / c_soft) ** 2,
        blocked_fn=lambda P: look(cut.astype(float), P) > 0.5, max_time=max_time)
    if verbose:
        print(f'  Hybrid A*(k={kprim:.2f}): {"성공" if path else "실패"}, 확장 {nexp}')
    if path is None:
        return None
    return np.array(path)[:, :2]


def refine(m, Rf, clear, kmax, ds=0.1, verbose=True):
    """조향 가능한 기준선 주변에서 QP(길이+곡률)로 다듬기"""
    C, _ = resample(ndimage.gaussian_filter1d(Rf, 1.0, axis=0, mode='wrap'), step=ds)
    N = normals(ndimage.gaussian_filter1d(C, 0.3 / ds, axis=0, mode='wrap'))
    lb, ub = bounds(m, C, N, clear)
    # 기준선 자체가 clear 미만인 구간(좁은 틈)은 기준선 유지
    c0 = m.clear(C)
    tight = c0 < clear
    lb[tight] = -0.01
    ub[tight] = 0.01
    ub = np.maximum(ub, lb + 1e-3)
    wc = np.full(len(C), (0.3 / ds) ** 2)
    for rep in range(25):
        a = solve_offsets(C, N, lb, ub, wc)
        Q = C + N * a[:, None]
        k = ndimage.uniform_filter1d(np.abs(curvature(Q)), 3, mode='wrap')
        bad = k > kmax * 0.92
        if not bad.any():
            break
        wc[ndimage.binary_dilation(bad, iterations=int(0.6 / ds))] *= 1.8
    return Q


def check(m, Q):
    Q2, L = resample(Q, step=0.05)
    k = ndimage.uniform_filter1d(np.abs(curvature(Q2)), 3, mode='wrap')
    return Q2, L, float(k.max()), float(m.clear(Q2).min())


def avoid_dp(m, R, ds_st=0.3, verbose=True):
    """장애물(지도 블롭)을 반영한 전역 회피 DP: 레이스라인 R 기준 횡오프셋 경로 (폐루프)"""
    t0 = time.time()
    Rs, L = resample(R, step=ds_st)
    K = len(Rs)
    N = normals(ndimage.gaussian_filter1d(Rs, 1.0, axis=0, mode='wrap'))
    offs = np.round(np.arange(-1.6, 1.6001, 0.04), 3)
    J = len(offs)
    wall = m.dist - STATIC_BIAS
    obs = ndimage.distance_transform_edt(~m.blobs) * m.res if m.blobs.any() else np.full_like(m.dist, 9.0)

    def look(A, Q):
        r = np.floor(m.H - (Q[:, 1] - m.oy) / m.res).astype(int)
        c = np.floor((Q[:, 0] - m.ox) / m.res).astype(int)
        ins = (r >= 0) & (r < m.H) & (c >= 0) & (c < m.W)
        out = np.zeros(len(Q))
        out[ins] = A[r[ins], c[ins]]
        return out

    def body(P, H):
        u = np.stack([np.cos(H), np.sin(H)], -1).reshape(-1, 2)
        Pf = P.reshape(-1, 2)
        cw = np.full(len(Pf), 9.0)
        co = np.full(len(Pf), 9.0)
        for off in BODY_OFF:
            Q = Pf + off * u
            cw = np.minimum(cw, look(wall, Q))
            co = np.minimum(co, look(obs, Q))
        return cw.reshape(P.shape[:-1]), co.reshape(P.shape[:-1])
    # 폐루프 DP 의 고정점(오프셋 0)은 박스에서 가장 먼 정거장으로: 출발선 근처에 고정하면
    # 게이트 앞 정렬 경로가 고정점에서 억지로 꺾여(S자) 2랩째부터 흔들린 채 게이트 진입
    ka = int(np.argmax(look(obs, Rs)))
    Rs = np.roll(Rs, -ka, 0)
    N = np.roll(N, -ka, 0)
    nodes = Rs[:, None, :] + N[:, None, :] * offs[None, :, None]
    lam = np.linspace(0.0, 1.0, 5)[1:]
    INF = 1e9
    j0 = int(np.argmin(np.abs(offs)))

    # 정거장 사이 에지(from j -> to j) 기본 비용/여유는 기준과 무관 -> 한 번만 계산
    dO = offs[None, :] - offs[:, None]
    EC, CM = [], []
    for k in range(1, K + 1):
        A = nodes[(k - 1) % K]
        B = nodes[k % K]
        seg = A[:, None, None, :] * (1 - lam)[None, None, :, None] + B[None, :, None, :] * lam[None, None, :, None]
        hd = np.arctan2(B[None, :, 1] - A[:, None, 1], B[None, :, 0] - A[:, None, 0])
        cw, co = body(seg, np.broadcast_to(hd[:, :, None], seg.shape[:3]))
        cm = np.minimum(cw, co).min(2)
        f_t = np.clip((0.25 - cm) / 0.08, 0, 1)
        ec = ((0.6 + 80.0 * f_t) * dO ** 2 / ds_st + 0.6 * ds_st * offs[None, :] ** 2
              + ds_st * (40.0 * np.maximum(0, 0.30 - cw) ** 2 + 150.0 * np.maximum(0, 0.45 - co) ** 2).mean(2))
        ec[np.abs(dO) > 0.28 * ds_st / 0.4] = INF
        EC.append(ec)
        CM.append(cm)
    # 2차 DP: 상태 = (직전 정거장 오프셋, 현재 오프셋) -> 세 점으로 곡률 계산, 차량이 돌 수 있는 곡률만 허용
    # 곡률 ~= k_ref/(1 - k_ref*o) + o'' (o'' = 오프셋 2차 차분/ds^2)
    kref = curvature(Rs)
    SD = offs[:, None, None] - 2 * offs[None, :, None] + offs[None, None, :]      # (a, b, c)
    OPP = SD / ds_st ** 2
    W_K = 0.05

    def run(c_hard, klim):
        E = [np.where(cm < c_hard, INF, ec) for ec, cm in zip(EC, CM)]
        S = np.full((J, J), INF)
        S[j0, :] = E[0][j0, :]
        backs = [None, None]
        for k in range(2, K + 1):
            kr = kref[(k - 1) % K]
            kk = (kr / np.maximum(1 - kr * offs, 0.2))[None, :, None] + OPP
            curv = np.where(np.abs(kk) > klim, INF, W_K * ds_st * OPP ** 2)
            T = S[:, :, None] + curv + E[k - 1][None, :, :]
            b = np.argmin(T, 0)                                   # (b, c) -> 최적 a
            S = np.take_along_axis(T, b[None], 0)[0]
            backs.append(b)
        if S[:, j0].min() >= INF / 2:
            return None
        seq = [j0, int(np.argmin(S[:, j0]))]                     # 정거장 K(=0), K-1
        for k in range(K, 2, -1):
            seq.append(int(backs[k][seq[-1], seq[-2]]))
        return np.array([j0] + seq[::-1][:-1])                   # 정거장 0..K-1 (정거장 0 = 고정점)
    seq = None
    for ch, kl in ((0.165, 1.5), (0.142, 1.5), (0.165, 1.75), (0.142, 1.75), (0.12, 1.75), (0.12, 99.0)):
        seq = run(ch, kl)
        if seq is not None:
            break
    if seq is None:
        if verbose:
            print('  회피 DP 실패: 장애물 무시 레이스라인 사용')
        return R
    o = offs[seq]
    # 평활(간격 0.3m 기준 sigma=1) 후 충돌검사, 위반 구간은 원본 유지
    o_s = ndimage.gaussian_filter1d(o, 1.0, mode='wrap')
    P_s = Rs + N * o_s[:, None]
    d = np.roll(P_s, -1, 0) - np.roll(P_s, 1, 0)
    cw, co = body(P_s[:, None, :], np.arctan2(d[:, 1], d[:, 0])[:, None])
    bad = np.minimum(cw, co)[:, 0] < ch
    o_f = np.where(ndimage.binary_dilation(bad, iterations=2), o, o_s)
    P = resample(Rs + N * o_f[:, None], step=0.1)[0]
    if verbose:
        print(f'  장애물 회피 DP: 최대 오프셋 {np.abs(o_f).max():.2f}m, c_hard={ch}, 곡률한도 {kl}  {time.time() - t0:.1f}s')
    return P


def make(yml, x0=0.0, y0=0.0, yaw0=0.0, clear=0.30, kmax=1.25, out=None, verbose=True, traj=None, use_astar=False):
    t0 = time.time()
    T3 = np.loadtxt(traj, delimiter=',', skiprows=1, ndmin=2) if traj else None
    T = T3[:, :2] if T3 is not None else None
    m = GridMap(yml, T, drop_blobs=True)
    m_full = GridMap(yml, T)
    if verbose and m.blobs.any():
        nb = ndimage.label(m.blobs, structure=np.ones((3, 3)))[1]
        print(f'  독립 장애물 {nb}개는 레이스라인에서 제외(주행 중 회피)')
    best = None
    ref = None
    # 1) 빠른 방식: 최단선 + QP (장애물 없는 트랙은 대부분 여기서 끝)
    P = None
    Lt = float(np.sum(np.hypot(*np.diff(T, axis=0).T))) if T is not None and len(T) > 1 else 0.0
    if x0 is None:
        # 출발 pose 모름(제공 지도): 자동 후보 중 루프가 닫히는 것 3개를 뽑아 가장 긴 루프(트랙 한 바퀴) 사용
        found = []
        for cx, cy, cyaw in auto_poses(m):
            for c_min in (0.25, 0.20, 0.16, 0.13):
                try:
                    Pc = extract_loop(m, cx, cy, cyaw, c_min)
                except RuntimeError:
                    continue
                Lp = float(np.sum(np.hypot(*np.diff(np.vstack([Pc, Pc[:1]]), axis=0).T)))
                rr, cc = m.rc(Pc)
                hw = float(np.median(m.dist[np.clip(np.round(rr).astype(int), 0, m.H - 1),
                                            np.clip(np.round(cc).astype(int), 0, m.W - 1)]))
                found.append((Lp, cx, cy, cyaw, hw))
                break
            if len(found) >= 5:
                break
        if not found:
            raise RuntimeError('루프 추출 실패(자동 출발선 후보 없음)')
        # 같은 고리(길이 4 % 이내)끼리 묶고, 통로가 가장 좁은 고리 = 트랙(양쪽 덕트가 가까움).
        # 덕트 바깥 바닥이 지도에 빈칸이면 덕트–방 벽 사이 바깥 고리가 생기는데, 그쪽은 통로가 넓다
        # (다수결이면 단순 트랙에서 바깥 고리가 더 많이 나와 이김). 폭이 0.05 m 안으로 같으면 많이 나온 쪽, 그다음 짧은 쪽.
        groups = []
        for f in sorted(found):
            if groups and f[0] <= groups[-1][0][0] * 1.04:
                groups[-1].append(f)
            else:
                groups.append([f])
        gw = [float(np.median([f[4] for f in g])) for g in groups]
        k = min(range(len(groups)), key=lambda i: (round(gw[i] / 0.05), -len(groups[i]), groups[i][0][0]))
        g = groups[k]
        _, x0, y0, yaw0, _ = g[0]
        if verbose:
            print(f'  자동 출발선: ({x0:.2f}, {y0:.2f}, {yaw0:.2f}), 후보 루프 길이 '
                  + ', '.join(f'{f[0]:.1f}' for f in found))
            if len(groups) > 1:
                print('  고리 여러 개(트랙 밖 통로 가능): '
                      + ', '.join(f'{gr[0][0]:.1f} m 통로 반폭 {w:.2f}' + (' ← 선택' if i == k else '')
                                  for i, (gr, w) in enumerate(zip(groups, gw))) + ' → _raceline.png 로 확인')
    for nc, (cx, cy, cyaw) in enumerate(start_candidates(m, x0, y0, yaw0, T3)):
        if nc > 60:
            break
        for c_min in (0.25, 0.20, 0.16, 0.13):
            try:
                P = extract_loop(m, cx, cy, cyaw, c_min)
            except RuntimeError:
                continue
            Lp = float(np.sum(np.hypot(*np.diff(np.vstack([P, P[:1]]), axis=0).T)))
            if Lt > 0 and Lp < 0.5 * Lt:         # 출발선 끝 너머로 새서 생긴 짧은 고리
                P = None
                continue
            P = deseam(m, P, (cx, cy), min(c_min, 0.16))
            break
        if P is not None:
            if nc and verbose:
                print(f'  출발선 보정: 매핑 끝 자세에서 출발선이 트랙을 못 자름 → ({cx:.2f}, {cy:.2f}) 에서 추출')
            break
    if P is not None:
        try:
            q = optimize(m, P, clear, kmax, verbose=verbose)
        except Exception as e:              # 최단선이 무너지는 등(얇은 섬) → 아래 중앙 루프 다듬기로
            if verbose:
                print(f'  [QP] 실패: {e}')
            q = (P, 0.0, 1e9, 0.0)
        if verbose:
            print(f'  [QP] 길이 {q[1]:.2f}m 최대곡률 {q[2]:.2f} 최소벽거리 {q[3]:.2f}m')
        if q[2] <= K_ACCEPT and q[3] >= min(clear, c_min) - 0.03:
            best, ref = q, P
        else:
            # 최단선 QP 가 곡률을 못 맞춤(얇은 섬을 바짝 감는 U턴: 2026-11-25·12-02 실차 지도) →
            # 추출 루프(중앙 선호)를 평활한 뒤 그 주변에서 QP 다듬기. 곡률·여유 만족하는 것 중 가장 짧은 것
            cands = []
            for sg in (4, 6, 8):
                try:
                    C = resample(ndimage.gaussian_filter1d(P, sg, axis=0, mode='wrap'), step=0.1)[0]
                    cands.append(check(m, refine(m, C, clear, kmax, verbose=False)))
                except Exception:
                    pass
            ok = [c for c in cands if c[2] <= K_ACCEPT and c[3] >= min(clear, c_min) - 0.06]
            if ok:
                best, ref = min(ok, key=lambda c: c[1]), P
                if verbose:
                    print(f'  중앙 루프 다듬기 채택: 길이 {best[1]:.2f}m 곡률 {best[2]:.2f} 여유 {best[3]:.2f}')
        if best is None and q[3] < 0.12:
            # QP 결과가 벽/장애물에 너무 가까움 -> 추출 루프(중앙 선호)를 약하게 평활해 사용
            for sg in (4, 2, 1):
                cand = check(m, resample(ndimage.gaussian_filter1d(P, sg, axis=0, mode='wrap'), step=0.1)[0])
                if cand[3] >= 0.15:
                    break
            if verbose:
                print(f'  QP 여유 부족 -> 중앙 루프 사용: 길이 {cand[1]:.2f}m 곡률 {cand[2]:.2f} 여유 {cand[3]:.2f}')
            best, ref = cand, P
    # 2) (옵션 --astar) 곡률/여유 미달 시 전역 Hybrid A* 기준선. 기본은 QP 결과 사용(회피는 주행 플래너 담당)
    if best is None and not use_astar and P is not None:
        best, ref = q, P
        if verbose:
            print('  참고: 곡률 한도 초과 구간은 주행 시 감속/로컬 플래너가 처리')
    if best is None:
        for kp, ch in ((kmax, 0.165), (1.7, 0.14)):
            ref = hybrid_reference(m, x0, y0, yaw0, kp, c_hard=ch, max_time=15.0, verbose=verbose)
            if ref is not None:
                break
        if ref is not None:
            Qa = check(m, ref)
            Qr = check(m, refine(m, ref, clear, max(kmax, kp), verbose=verbose))
            if verbose:
                print(f'  [A*] 기준선 길이 {Qa[1]:.2f}m 곡률 {Qa[2]:.2f} 여유 {Qa[3]:.2f} / '
                      f'다듬기 길이 {Qr[1]:.2f}m 곡률 {Qr[2]:.2f} 여유 {Qr[3]:.2f}')
            if Qr[2] <= max(kmax, kp) * 1.15 and Qr[3] >= min(Qa[3], clear) - 0.03:
                best = Qr
            else:
                Qs2 = check(m, resample(ndimage.gaussian_filter1d(ref, 1.5, axis=0, mode='wrap'), step=0.1)[0])
                best = Qs2 if Qs2[3] >= Qa[3] - 0.02 else Qa
        elif P is not None:
            best, ref = q, P
            print('  경고: 곡률 한도 초과 경로 사용(오버레이 확인)')
        else:
            raise RuntimeError('루프 추출 실패')
    if m.blobs.any():
        best = check(m_full, avoid_dp(m, best[0], verbose=verbose))
    R, L, kx, dmin = best
    i0 = int(np.argmin(np.hypot(R[:, 0] - x0, R[:, 1] - y0)))
    R = np.roll(R, -i0, 0)
    if verbose:
        print(f'레이스라인: 길이 {L:.2f}m, 최대곡률 {kx:.2f}(한도 {kmax}), 최소벽거리 {dmin:.2f}m, '
              f'점 {len(R)}개  총 {time.time() - t0:.1f}s')
    if out:
        np.savetxt(out, R, delimiter=',', fmt='%.4f', header='x,y', comments='')
        overlay(m, [(ref, (0, 0, 255)), (R, (255, 0, 0))], os.path.splitext(out)[0] + '.png',
                start=(x0, y0, yaw0))
    return R, m


def overlay(m, paths, png, start=None, S=3):
    rgb = Image.fromarray(np.stack([m.img] * 3, 2)).resize((m.W * S, m.H * S), Image.NEAREST)
    dr = ImageDraw.Draw(rgb)
    for A, col in paths:
        r, c = m.rc(np.vstack([A, A[:1]]))
        dr.line([(float(cc) * S + S / 2, float(rr) * S + S / 2) for rr, cc in zip(r, c)], fill=col, width=2)
    if start is not None:
        x, y, yaw = start
        r, c = m.rc(np.array([[x, y], [x + 0.6 * math.cos(yaw), y + 0.6 * math.sin(yaw)]]))
        pts = [(float(cc) * S, float(rr) * S) for rr, cc in zip(r, c)]
        dr.line(pts, fill=(0, 170, 0), width=4)
        dr.ellipse([pts[0][0] - 6, pts[0][1] - 6, pts[0][0] + 6, pts[0][1] + 6], outline=(0, 170, 0), width=3)
    rgb.save(png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map', nargs='?', default=os.path.join(WS, 'maps', 'exam', 'map.yaml'))
    ap.add_argument('out', nargs='?', default=None, help='기본: MAP_raceline.csv')
    ap.add_argument('pose', nargs='*', type=float, help='출발 pose. 생략 시 궤적(--traj) 마지막 행')
    ap.add_argument('--clear', type=float, default=0.30)
    ap.add_argument('--traj', default=None, help='매핑 주행 궤적 csv(x,y)')
    ap.add_argument('--astar', action='store_true', help='QP 곡률 미달 시 전역 Hybrid A* 시도(느림)')
    ap.add_argument("--kmax", type=float, default=1.25)
    a = ap.parse_args()
    if a.out is None:
        a.out = os.path.splitext(a.map)[0] + '_raceline.csv'
    if a.traj is None and os.path.exists(os.path.splitext(a.map)[0] + '_traj.csv'):
        a.traj = os.path.splitext(a.map)[0] + '_traj.csv'
    if not a.pose and a.traj:
        a.pose = list(np.loadtxt(a.traj, delimiter=',', skiprows=1)[-1, :3])
        print(f'출발 pose(궤적 마지막) = ({a.pose[0]:.2f}, {a.pose[1]:.2f}, {a.pose[2]:.2f})', flush=True)
    if a.pose:
        x0, y0, yaw0 = (list(a.pose) + [0.0, 0.0, 0.0])[:3]
    else:                       # 제공 지도(궤적 없음): 출발선 자동, 진행 방향은 주행 노드가 출발 때 차 방향으로 맞춤
        x0 = y0 = yaw0 = None
        print('출발 pose·궤적 없음 → 출발선 자동 선택', flush=True)
    make(a.map, x0, y0, yaw0, a.clear, a.kmax, a.out, traj=a.traj, use_astar=a.astar)


if __name__ == '__main__':
    main()
