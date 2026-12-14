#!/usr/bin/env python3
"""주행 로그 요약 (race 가 정지할 때 자동 출력, race log 로 다시 보기). 표준 라이브러리만 사용(로봇 호스트에서 실행).

  python3 log_summary.py maps/real/logs/이름_MMDD_HHMMSS.log
"""
import re
import statistics
import sys

ANSI = re.compile(r'\x1b\[[0-9;]*m')
ST = re.compile(r'\[\s*([\d.]+)s\] lap(\d+) s=\s*([-\d.]+) v=([-\d.]+)/([-\d.]+) o=([-+\d.]+) clr=([-\d.]+) '
                r'obs=(\d+)\s*(BLOCK)?\s*(TIGHT)?\s*k=(\d+) plan=(\d+)ms')
LAP = re.compile(r'=== LAP (\d+): ([\d.]+)s ===')
EVENT = ('탈출', '후진', 'Hybrid', 'STUCK', '막힘', '갇힘', '충돌')


def main(path):
    lines = [ANSI.sub('', x.rstrip('\n')) for x in open(path, encoding='utf-8', errors='replace')]
    laps, st, ev, loc, warn = [], [], [], [], []
    steer = race = None
    n_pause = n_resume = n_lost = n_jump = n_moved = 0
    t_last = 0.0
    for x in lines:
        m = ST.search(x)
        if m:
            t_last = float(m.group(1))
            st.append(dict(t=t_last, lap=int(m.group(2)), s=float(m.group(3)), v=float(m.group(4)), vc=float(m.group(5)),
                           o=float(m.group(6)), clr=float(m.group(7)), obs=int(m.group(8)), block=bool(m.group(9)),
                           tight=bool(m.group(10)), k=int(m.group(11)), plan=int(m.group(12))))
            continue
        m = LAP.search(x)
        if m:
            laps.append((int(m.group(1)), float(m.group(2))))
            continue
        if '[조향 자동보정]' in x:
            steer = x.split('[조향 자동보정]')[1].strip()
        elif '[QP]' in x or '레이스라인' in x and ('길이' in x or '실패' in x):
            race = x.split('] ', 1)[-1].strip().removeprefix('레이스라인:').strip()
        elif '[위치] 확정' in x or '[위치] 후보 ' in x or '[위치] 애매' in x:
            loc.append(x.split('[위치]')[1].strip())
        elif '[위치 OK] 수동 지정' in x:
            loc.append('수동 지정(2D Pose)')
        if '[정지] 조종기' in x and 'controller' in x:
            n_pause += 1
        if '[재출발]' in x and 'controller' in x:
            n_resume += 1
        if '위치 불확실' in x:
            n_lost += 1
        if '후보 바뀜' in x:
            n_jump += 1
        if '차가 옮겨짐' in x:
            n_moved += 1
        if any(k in x for k in EVENT) and '[bringup]' not in x:
            ev.append((t_last, x.split('] ', 1)[-1].strip()[:110]))
        if ('ERROR' in x or 'Traceback' in x or 'Error' in x) and 'sending signal' not in x:
            warn.append(x.strip()[:120])
    print(f'── 주행 요약: {path.rsplit("/", 1)[-1]}')
    if race:
        print(f'  레이스라인: {race[:110]}')
    if loc:
        print(f'  위치: 확정·후보 {len(loc)}번, 마지막 = {loc[-1][:100]}')
    if laps:
        ts = [t for _, t in laps]
        print(f'  LAP {len(laps)}개: ' + ', '.join(f'{t:.2f}' for t in ts) + f'  (최고 {min(ts):.2f} s)')
    else:
        print('  LAP 없음')
    if st:
        run = [r for r in st if r['vc'] > 0.05] or st
        pl = sorted(r['plan'] for r in run)
        print(f'  주행 {st[-1]["t"]:.0f} s: 실제 속도 평균 {statistics.mean(r["v"] for r in run):.2f} m/s, '
              f'횡편차 |o| 최대 {max(abs(r["o"]) for r in run):.2f} m, 경로 최소여유 {min(r["clr"] for r in run):.2f} m, '
              f'obs 최대 {max(r["obs"] for r in run)}')
        print(f'  계획 plan: 중앙 {pl[len(pl) // 2]} ms, 90 % {pl[int(len(pl) * 0.9)]} ms, 최대 {pl[-1]} ms   '
              f'BLOCK {sum(r["block"] for r in run)}줄, TIGHT {sum(r["tight"] for r in run)}줄 (상태 줄 {len(run)}개)')
        low = [r for r in run if r['clr'] < 0.06 or r['block']]
        if low:
            print('  빠듯·막힘 순간: ' + ', '.join(f'{r["t"]:.0f}s(lap{r["lap"]} s={r["s"]:.1f} clr={r["clr"]:.2f}'
                                                   f'{" BLOCK" if r["block"] else ""})' for r in low[:6]) + (' …' if len(low) > 6 else ''))
    if steer:
        print(f'  조향 자동보정(마지막): {steer[:100]}')
    print(f'  SWB 정지 {n_pause}번 / 재출발 {n_resume}번, 차 옮김 감지 {n_moved}, 위치 후보 바뀜 {n_jump}, 위치 불확실 경고 {n_lost}')
    if ev:
        print(f'  막힘·탈출 관련 {len(ev)}줄:')
        for t, x in ev[:6]:
            print(f'    {t:6.1f}s  {x}')
    if warn:
        print(f'  오류 {len(warn)}줄 (마지막): {warn[-1]}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
