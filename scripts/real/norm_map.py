#!/usr/bin/env python3
"""제공 지도(조교 pgm/yaml, 형식 모름) → 우리 표준 형식으로 변환. run.sh given/prep 이 지도를 복사할 때 사용.

  python3 norm_map.py 원본.yaml 출력경로/이름     → 이름.pgm + 이름.yaml
표준 = P5 8비트, 벽 0 / 미관측 205 / 빈칸 254, mode trinary, negate 0, origin 각도 0 (loop_mapper 저장 형식과 같다).
우리 코드(레이스라인·위치추정·주행)는 이 형식만 가정하므로 여기서 한 번에 맞춘다.
읽는 규칙 = ROS map_server: 밝기 v(색이면 평균) → p = (255 − v)/255 (negate 1 이면 v/255).
  trinary·scale: p > occupied_thresh = 벽, p < free_thresh = 빈칸, 그 사이 = 미관측 (알파 < 128 = 미관측). 단 밝기 205 는 항상 미관측(map_saver 저장값)
  raw: v 가 점유율(0~100) 그대로, 100 초과 = 미관측
잡점 정리: 벽과 떨어진 30 cm 미만 점유 덩어리(지도 잡음·먼지·매핑 때 지나간 사람 발) = 빈칸으로. 레이스라인이 이것을 장애물로 보고 돌아가면
  곡률이 커진다(시뮬 망가뜨린 지도 1.40 → 1.66~2.65). 진짜 작은 물체는 주행 중 라이다가 실시간으로 잡는다.
그 밖: 16비트·P2(텍스트)·png 등 PIL 이 읽는 이미지, origin 각도 ≠ 0 이면 회전해 축 정렬, image 절대경로.
"""
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image


def load_gray(path):
    im = Image.open(path)
    alpha = None
    if im.mode in ('I;16', 'I;16B', 'I;16L', 'I'):
        a = np.array(im).astype(np.float64)
        mx = 65535.0 if a.max() > 255 else 255.0
        g = a * (255.0 / mx)
    else:
        if im.mode in ('RGBA', 'LA', 'PA') or (im.mode == 'P' and 'transparency' in im.info):
            ra = im.convert('RGBA')
            alpha = np.array(ra)[:, :, 3]
            im = ra.convert('RGB')
        if im.mode in ('RGB', 'P', 'CMYK', 'YCbCr'):
            g = np.array(im.convert('RGB')).astype(np.float64).mean(axis=2)
        else:
            g = np.array(im.convert('L')).astype(np.float64)
    return g, alpha


def classify(g, alpha, y):
    mode = str(y.get('mode', 'trinary')).lower()
    occ_t = float(y.get('occupied_thresh', 0.65))
    free_t = float(y.get('free_thresh', 0.25))
    out = np.full(g.shape, 205, np.uint8)
    if mode == 'raw':
        v = np.round(g)
        out[(v <= 100) & (v >= occ_t * 100)] = 0
        out[(v <= 100) & (v <= free_t * 100)] = 254
        return out
    p = g / 255.0 if int(y.get('negate', 0)) else (255.0 - g) / 255.0
    out[p > occ_t] = 0
    out[p < free_t] = 254
    if not int(y.get('negate', 0)):
        out[np.abs(g - 205) < 1] = 205      # 205 = map_saver 의 미관측 값. free_thresh 0.25 로 저장된 지도(조교 practice_map)는
                                            # 규칙대로면 p 0.196 < 0.25 = 빈칸이 돼 레이스라인이 트랙 밖으로 나간다
    if alpha is not None:
        out[alpha < 128] = 205
    return out


def drop_specks(img, res, max_size=0.30):
    """벽과 안 붙은 작은 점유 덩어리 → 빈칸(주변이 빈칸일 때만). 반환 (img, 지운 개수)"""
    from scipy import ndimage
    occ = img == 0
    lab, n = ndimage.label(occ, structure=np.ones((3, 3)))
    if n == 0:
        return img, 0
    out, k = img.copy(), 0
    for i, sl in enumerate(ndimage.find_objects(lab), 1):
        h, w = (sl[0].stop - sl[0].start) * res, (sl[1].stop - sl[1].start) * res
        if math.hypot(h, w) >= max_size:
            continue
        r0, r1 = max(sl[0].start - 3, 0), sl[0].stop + 3      # 주변 3칸 창에서만 계산(빠르게)
        c0, c1 = max(sl[1].start - 3, 0), sl[1].stop + 3
        me = lab[r0:r1, c0:c1] == i
        ring = ndimage.binary_dilation(me, iterations=2) & ~me
        if ring.any() and (img[r0:r1, c0:c1][ring] == 254).mean() > 0.6:
            out[r0:r1, c0:c1][me] = 254
            k += 1
    return out, k


def unrotate(img, res, ox, oy, yaw):
    """origin 각도 yaw 인 지도(이미지 행 0 = 위) → 축 정렬 지도. 반환 (img, ox, oy)."""
    H, W = img.shape
    c, s = math.cos(yaw), math.sin(yaw)
    # 원본 칸 (i 열, j 행-아래부터) 의 세계 좌표 = origin + R(yaw)·(i, j)·res
    cx = np.array([0, W, 0, W]) * res
    cy = np.array([0, 0, H, H]) * res
    wx, wy = ox + c * cx - s * cy, oy + s * cx + c * cy
    nx0, ny0 = wx.min(), wy.min()
    NW, NH = int(math.ceil((wx.max() - nx0) / res)), int(math.ceil((wy.max() - ny0) / res))
    jj, ii = np.mgrid[0:NH, 0:NW]                   # jj = 아래부터 행
    X, Y = nx0 + (ii + 0.5) * res - ox, ny0 + (jj + 0.5) * res - oy
    u, v = (c * X + s * Y) / res, (-s * X + c * Y) / res       # 원본 칸(열, 아래부터 행)
    ui, vi = np.floor(u).astype(int), np.floor(v).astype(int)
    ok = (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
    up = img[::-1]                                  # 행 0 = 아래
    out = np.full((NH, NW), 205, np.uint8)
    out[ok] = up[vi[ok], ui[ok]]
    return out[::-1], float(nx0), float(ny0)


def main(src, dst):
    y = yaml.safe_load(open(src))
    p = str(y['image'])
    if not os.path.isabs(p):
        p = os.path.join(os.path.dirname(os.path.abspath(src)), p)
    g, alpha = load_gray(p)
    img = classify(g, alpha, y)
    res = float(y['resolution'])
    img, nsp = drop_specks(img, res)
    org = list(y.get('origin', [0, 0, 0])) + [0, 0, 0]
    ox, oy, yaw = float(org[0]), float(org[1]), float(org[2])
    note = ''
    if abs(yaw) > 1e-4:
        img, ox, oy = unrotate(img, res, ox, oy, yaw)
        note = f', origin 각도 {math.degrees(yaw):.1f}° → 회전해 맞춤'
    H, W = img.shape
    os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
    with open(dst + '.pgm', 'wb') as f:
        f.write(f'P5\n{W} {H}\n255\n'.encode())
        f.write(np.ascontiguousarray(img).tobytes())
    with open(dst + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(dst)}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{ox:.4f}, {oy:.4f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    n_occ, n_free = int((img == 0).sum()), int((img == 254).sum())
    print(f'[지도] {os.path.basename(p)} {W}×{H} 칸, {res} m/칸 ({W * res:.1f}×{H * res:.1f} m), 벽 {n_occ}칸, 빈칸 {n_free}칸, '
          f'mode {y.get("mode", "trinary")}, negate {y.get("negate", 0)}{note}' + (f', 잡점 {nsp}개 지움' if nsp else ''), flush=True)
    if n_occ == 0 or n_free == 0:
        print('[지도] 경고: 벽 또는 빈칸이 하나도 없음 → 지도 형식(negate·thresh) 확인', flush=True)
        sys.exit(2)


if __name__ == '__main__':
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1], sys.argv[2])
