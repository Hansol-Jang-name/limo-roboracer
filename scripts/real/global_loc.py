"""전역 위치 찾기: 정지 상태 스캔 한 장을 지도 전체에 맞춰 자세(x, y, yaw)를 찾는다.

출발 위치를 상대가 정하고 차를 들어서 놓으므로 초기 자세를 모른다 → 엔터 전 대기 중 localizer 가 반복 호출.
1) 거친 탐색: 빈칸(벽에서 0.12 m 이상) 0.1 m 격자 × 5° 방향, 빔 40개
2) 정밀화: 상위 후보 주변 ±0.1 m(2.5 cm) × ±6°(1.5°), 빔 80개
3) 판정: 1등 점수와, 1등에서 1.5 m 또는 30° 이상 떨어진 2등 점수의 차 → 확정 / 애매(대칭 트랙 등)
점수 = 빔 끝점-벽 거리의 가우시안 평균(0~1, 1 = 모든 빔이 벽에 정확히 맞음).
"""
import math

import numpy as np

SIG = 0.06              # 정밀 점수 가우시안 폭(m)
SIG_C = 0.15            # 거친 탐색 점수 폭: 격자(0.1 m, 4°) 오차로 먼 빔이 빗나가도 정답 후보가 남게
STEP_XY, STEP_TH = 0.10, math.radians(4)
N_COARSE, N_FINE = 60, 120   # 후보 수(top 50)가 정확도에 중요: top 20 이면 잘못 확정 생김. 코어 1개 1.3 s(노트북)
MIN_CLEAR = 0.12        # 차 중심이 벽에서 이 거리 이상인 칸만 후보
OK_SCORE = 0.45         # 확정 최소 점수
OK_MARGIN = 0.06        # 1등 - 2등 최소 차이(스캔 1장)
OK_MARGIN_MULTI = 0.02  # 스캔 여러 장 평균일 때. 0.05 로 올리면 틀린 확정은 줄지만(현장·지도 차이 시험) 긴 직선에서 후보 20곳 출발이
                        # 잦아지고, 옆·앞 장애물이 있으면 달리다 틀린 후보로 바뀌어 덕트 충돌(시뮬) → 0.02 유지
HYP_MARGIN = 0.12       # 애매할 때 함께 추적할 후보: 1등 점수 - 0.12 이상(현장·지도 차이로 정답이 1등보다 0.04~0.11 낮을 수 있음)
HYP_MIN_SCORE = 0.30    # 확정 기준(0.45)에 못 미쳐도 1등이 이 이상이면 후보 여러 곳으로 출발 가능(READY 가 영영 안 뜨는 것 방지)
HYP_MAX = 20            # 반원 U턴은 원호 위 어디든 같은 모양(연속) → 점 몇 개가 아니라 원호를 덮을 만큼
W_FREE = 0.7            # 빈 공간 위반 감점: 빔이 지나간 길(25·50·75 %, 끝점 15 cm 앞)이 지도 빈칸이 아니면
                        # (끝점-가까운 벽 거리만 보면 빔이 벽을 뚫는 틀린 자세도 점수가 높음 → 방향 40° 틀린 자세가 1등)


FG_MAX_LEN = 0.6        # 앞에 떠 있는 작은 물체(상대 차·장애물·사람 다리) 최대 길이(m): 위치 찾기 스캔에서 뺀다
FG_JUMP = 0.25          # 덩어리 양 끝에서 뒤쪽(배경)까지 거리 차 최소(m)


def drop_foreground(a, r, max_len=FG_MAX_LEN, jump=FG_JUMP):
    """정지 스캔에서 '앞에 떠 있는 작은 덩어리'를 뺀다 → (a, r, 뺀 점 수).
    출발할 때 바로 옆의 상대 차·앞의 장애물은 지도에 없어서 진짜 자세의 점수를 깎고, 모양이 비슷한 다른 직선을
    1등으로 만들었다(시뮬: 옆 0.35 m 상자 + 앞 2.2 m 상자 → 반대편 직선·반대 방향 후보로 출발, 덕트 접촉).
    판단(자세 몰라도 됨): 각도 순 연속 점을 거리 차로 끊어 덩어리로 나누고, 길이 < max_len 이면서 양쪽 이웃이
    jump 이상 멀거나(배경) 점이 없으면 앞 물체. 벽은 길게 이어져 남는다."""
    n = len(r)
    if n < 10:
        return a, r, 0
    inc = np.median(np.diff(a)) if n > 1 else 0.01
    brk = (np.abs(np.diff(r)) > np.maximum(0.1, 0.05 * r[:-1])) | (np.diff(a) > 3 * inc)
    starts = np.concatenate([[0], np.nonzero(brk)[0] + 1])
    ends = np.concatenate([starts[1:], [n]])
    keep = np.ones(n, bool)
    for k, (i0, i1) in enumerate(zip(starts, ends)):
        x0, y0 = r[i0] * math.cos(a[i0]), r[i0] * math.sin(a[i0])
        x1, y1 = r[i1 - 1] * math.cos(a[i1 - 1]), r[i1 - 1] * math.sin(a[i1 - 1])
        if math.hypot(x1 - x0, y1 - y0) >= max_len:
            continue
        # 이웃: 각도 간격이 크면(빈 방향 = 먼 배경) 배경으로 본다. 스캔 끝은 모름 → 반대쪽만 본다
        lb = i0 == 0 or (a[i0] - a[i0 - 1] > 3 * inc) or r[i0 - 1] > r[i0] + jump
        rb = i1 == n or (a[i1] - a[i1 - 1] > 3 * inc) or r[i1] > r[i1 - 1] + jump
        if i0 == 0 and i1 == n:
            continue
        if lb and rb:
            keep[i0:i1] = False
    return a[keep], r[keep], int((~keep).sum())


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class GlobalLoc:
    def __init__(self, dist, res, ox, oy, free, occ=None):
        """dist: 벽까지 거리장(행 0 = y 최소), free: 빈칸 bool(같은 모양), occ: 점유 bool.
        occ 를 주면 거리장을 '벽 표면'(빈칸과 맞닿은 점유 칸) 기준으로 다시 만든다: 벽이 두껍게 그려진 지도
        (덕트를 꽉 찬 원통으로 그린 지도 등)에서 벽 속 깊이 떨어진 빔 끝점도 만점이 되어 틀린 자세가 1등 하던 문제"""
        if occ is not None:
            from scipy.ndimage import binary_dilation, distance_transform_edt
            edge = occ & binary_dilation(free, np.ones((3, 3), bool))
            if edge.any():
                dist = np.minimum(distance_transform_edt(~edge) * res, 1.0).astype(np.float32)
        self.dist, self.res, self.ox, self.oy = dist, res, ox, oy
        self.H, self.W = dist.shape
        self.free = free
        k = max(1, int(round(STEP_XY / res)))
        cand = free & (dist >= MIN_CLEAR)
        mask = np.zeros_like(cand)
        mask[::k, ::k] = True
        iy, ix = np.nonzero(cand & mask)
        self.cx = ox + (ix + 0.5) * res
        self.cy = oy + (iy + 0.5) * res

    def _lookup(self, X, Y):
        ix = np.floor((X - self.ox) / self.res).astype(np.int32)
        iy = np.floor((Y - self.oy) / self.res).astype(np.int32)
        inside = (ix >= 0) & (ix < self.W) & (iy >= 0) & (iy < self.H)
        d = np.full(X.shape, 1.0, np.float32)
        d[inside] = self.dist[iy[inside], ix[inside]]
        return d

    def _isfree(self, X, Y):
        ix = np.floor((X - self.ox) / self.res).astype(np.int32)
        iy = np.floor((Y - self.oy) / self.res).astype(np.int32)
        inside = (ix >= 0) & (ix < self.W) & (iy >= 0) & (iy < self.H)
        f = np.zeros(X.shape, bool)
        f[inside] = self.free[iy[inside], ix[inside]]
        return f

    @staticmethod
    def _tf(x, y, th, P):
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        return x[:, None] + c * P[:, 0] - s * P[:, 1], y[:, None] + s * P[:, 0] + c * P[:, 1]

    def set_origin(self, o):
        """라이다 원점(base 좌표). 빈 공간 검사용 빔 경로 표본에 필요"""
        self.org = np.asarray(o, float)

    def _ray_samples(self, pts):
        o = getattr(self, 'org', np.zeros(2))
        v = pts - o
        r = np.hypot(v[:, 0], v[:, 1])
        S = [o + f * v for f in (0.25, 0.5, 0.75)]
        k = r > 0.3
        S.append(o + v[k] * ((r[k] - 0.15) / r[k])[:, None])
        return np.vstack(S)

    def score(self, x, y, th, pts, sig=SIG, samp=None):
        """x, y, th: (N,) 자세들, pts: (B, 2) base 좌표 빔 끝점, samp: 빔 경로 표본 → (N,) 점수"""
        X, Y = self._tf(x, y, th, pts)
        sc = np.exp(-0.5 * (self._lookup(X, Y) / sig) ** 2).mean(1)
        if samp is not None and len(samp):
            X, Y = self._tf(x, y, th, samp)
            sc = sc - W_FREE * (~self._isfree(X, Y)).mean(1)
        return sc

    @staticmethod
    def _pick(pts, n):
        return pts[np.linspace(0, len(pts) - 1, min(n, len(pts))).astype(int)]

    def line_cands(self, line, lat=0.5, dth=30.0):
        """출발 조건 후보: 차는 트랙 위 주행 방향으로 놓인다 → 레이스라인 옆 ±lat m, 방향 = 접선 ±dth°(정/역 양쪽).
        전체 탐색보다 후보가 훨씬 적고, 통로가 휜 덕트에서 비스듬한 틀린 자세(15~30°)를 원천 배제."""
        L = np.asarray(line, float)
        seg = np.hypot(*np.diff(np.vstack([L, L[:1]]), axis=0).T)
        s = np.concatenate([[0], np.cumsum(seg)])
        k = np.searchsorted(s[:-1], np.arange(0, s[-1], STEP_XY), side='right') - 1
        P = L[k]
        T = L[(k + 1) % len(L)] - L[k - 1]
        a = np.arctan2(T[:, 1], T[:, 0])
        N = np.stack([-np.sin(a), np.cos(a)], 1)
        offs = np.arange(-lat, lat + 1e-6, STEP_XY)
        X = (P[:, None, 0] + offs[None] * N[:, None, 0]).ravel()
        Y = (P[:, None, 1] + offs[None] * N[:, None, 1]).ravel()
        A = np.repeat(a, len(offs))
        ok = self._isfree(X[None], Y[None])[0] & (self._lookup(X[None], Y[None])[0] >= MIN_CLEAR)
        self.lc = (X[ok], Y[ok], A[ok], np.radians(np.arange(-dth, dth + 1e-6, STEP_TH / math.pi * 180)))
        self.line = (L, s[:-1], np.arctan2(*(np.roll(L, -1, 0) - np.roll(L, 1, 0))[:, ::-1].T), s[-1])

    def track_rel(self, p):
        """자세 → (트랙 진행거리, 옆 편차, 레이스라인 대비 방향). 원호 통로에서는 원 중심 회전한 자세들이
        라이다로 구분 안 되지만 이 값은 같다(= 주행에 같은 자세)"""
        L, s, a, tot = self.line
        i = int(np.argmin(np.hypot(L[:, 0] - p[0], L[:, 1] - p[1])))
        lat = -math.sin(a[i]) * (p[0] - L[i, 0]) + math.cos(a[i]) * (p[1] - L[i, 1])
        return s[i], lat, float(_wrap(p[2] - a[i])), tot

    def same_on_track(self, p, q, ds=1.5, dth=30.0):
        if getattr(self, 'line', None) is None:
            return math.hypot(p[0] - q[0], p[1] - q[1]) <= ds and abs(_wrap(p[2] - q[2])) <= math.radians(dth)
        sp, lp, hp, tot = self.track_rel(p)
        sq, lq, hq, _ = self.track_rel(q)
        d = abs((sp - sq + tot / 2) % tot - tot / 2)
        return d <= ds and abs(_wrap(hp - hq)) <= math.radians(dth) and abs(lp - lq) <= 0.5

    def search(self, pts, center=None, radius=None, top=50):
        """pts: (B, 2) base 좌표 빔 끝점. center=(x, y)·radius 주면 그 주변만(재위치).
        반환 dict(pose=(x, y, th), score, second, ok, n)"""
        cx, cy = self.cx, self.cy
        if center is not None:
            k = np.hypot(cx - center[0], cy - center[1]) <= radius
            cx, cy = cx[k], cy[k]
        if len(cx) == 0 or len(pts) < 10:
            return dict(pose=None, score=0.0, second=0.0, ok=False, n=0)
        pc = self._pick(pts, N_COARSE)
        if center is None and getattr(self, 'lc', None) is not None:      # 출발 조건 후보(레이스라인 근처·주행 방향)
            X, Y, A, D = self.lc
            ths = np.concatenate([D, D + math.pi])
            CX, CY = np.tile(X, len(ths)), np.tile(Y, len(ths))
            CT = (A[None] + ths[:, None]).ravel()
            S = self.score(CX, CY, CT, pc, SIG_C)
            pose_of = lambda f: (CX[f], CY[f], float(_wrap(CT[f])))     # noqa: E731
            cx = X
        else:
            ths = np.arange(-math.pi, math.pi, STEP_TH)
            S = np.empty((len(ths), len(cx)), np.float32)
            for i, t in enumerate(ths):
                S[i] = self.score(cx, cy, np.full(len(cx), t), pc, SIG_C)
            S = S.ravel()
            nc = len(cx)
            pose_of = lambda f: (cx[f % nc], cy[f % nc], ths[f // nc])   # noqa: E731
        # 상위 후보(서로 0.3 m / 20° 이상 떨어진 것)
        order = np.argsort(S)[::-1]
        cands = []
        for f in order[:4000]:
            p = pose_of(int(f))
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.3 or abs(_wrap(p[2] - q[2])) > math.radians(20)
                   for q in cands):
                cands.append(p)
                if len(cands) >= top:
                    break
        pf = self._pick(pts, N_FINE)
        sc_f = self._ray_samples(pf)
        refined = []
        for (x, y, t) in cands:
            for half, st, halft, stt in ((0.12, 0.03, 5.0, 1.0), (0.03, 0.01, 1.0, 0.25)):   # 2단계 정밀화
                g = np.arange(-half, half + 1e-6, st)
                gt = np.radians(np.arange(-halft, halft + 1e-6, stt))
                GX, GY, GT = (a.ravel() for a in np.meshgrid(g, g, gt, indexing='ij'))
                sc = self.score(x + GX, y + GY, t + GT, pf, samp=sc_f)
                k = int(np.argmax(sc))
                x, y, t = x + GX[k], y + GY[k], float(_wrap(t + GT[k]))
            refined.append((float(sc[k]), x, y, t))
        refined.sort(reverse=True)
        return self._decide(refined, len(cx))

    def _decide(self, refined, n, margin=OK_MARGIN):
        self.refined = refined
        b = refined[0]
        sec = 0.0
        for r in refined[1:]:
            # 좁은 덕트: 직선은 앞뒤 0.3~0.6 m, 원호는 원 중심 회전(앞 0.9 m + 24° 등)이 라이다로 구분 안 됨 —
            # 트랙 기준으로는 같은 자세라 주행에 지장 없음(첫 커브 뒤 파티클 필터가 바로잡음).
            # 트랙 기준 1.5 m 넘게 다른 곳·방향 30° 이상(반대 방향 등)만 위험한 2등으로 본다
            if not self.same_on_track(b[1:], r[1:]):
                sec = r[0]
                self.sec_pose = r[1:]
                break
        ok = b[0] >= OK_SCORE and b[0] - sec >= margin
        # 애매할 때: 점수가 1등과 거의 같은 '트랙 기준 서로 다른' 자세들(최대 HYP_MAX) → localizer 가 후보마다 파티클을
        # 나눠 뿌리고 달리면서 가려낸다(모양이 같은 구간: 반원 U턴, 비슷한 헤어핀 입구가 늘어선 직선, 대칭 트랙)
        hyps = [tuple(map(float, b[1:]))]
        if not ok and b[0] >= HYP_MIN_SCORE:
            for r in refined[1:]:
                if r[0] < b[0] - HYP_MARGIN:
                    break
                if all(math.hypot(r[1] - h[0], r[2] - h[1]) > 0.15 or abs(_wrap(r[3] - h[2])) > math.radians(8) for h in hyps):
                    hyps.append(tuple(map(float, r[1:])))
                    if len(hyps) >= HYP_MAX:
                        break
        return dict(pose=(float(b[1]), float(b[2]), b[3]), score=b[0], second=sec, ok=ok, n=n, hyps=hyps)

    def search_multi(self, scans, margin=OK_MARGIN_MULTI, center=None, radius=None):
        """정지 상태 스캔 여러 장: 첫 장으로 후보를 찾고, 상위 후보의 점수를 모든 장에서 평균해 판정.
        대칭 트랙(반대편에 같은 모양)에서 1등-2등 차이가 0.03 정도로 작아도 장마다 잡음이 달라 평균이 안정적."""
        R = self.search(scans[0], center=center, radius=radius)
        if R['pose'] is None or len(scans) < 2:
            return R
        cands = self.refined[:50]        # 첫 장 상위 50 전부(20개면 첫 장에서 20위 밖인 진짜 자세를 영영 못 고름 — 앞 물체가 가릴 때)
        P = np.array([c[1:] for c in cands])
        tot = np.zeros(len(P))
        for pts in scans:
            pf = self._pick(pts, N_FINE)
            tot += self.score(P[:, 0], P[:, 1], P[:, 2], pf, samp=self._ray_samples(pf))
        avg = tot / len(scans)
        refined = sorted(((float(avg[i]),) + tuple(cands[i][1:]) for i in range(len(P))), reverse=True)
        out = self._decide(refined, R['n'], margin)
        out['scans'] = len(scans)
        return out
