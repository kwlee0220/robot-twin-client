"""펑션베이 peg-in-hole 을 **학습 데이터 에피소드로 수집한다** — `peg_in_hole` 을 세션·에피소드 경계로 감싼 것이다.

    start_session ─┬─ reset_scene ─ start_episode ─ move_peg ─ stop_episode ─┬─ stop_session
                   └────────────────────────── N 회 ─────────────────────────┘

Isaac 쌓기 수집(`collect`)의 펑션베이 판이다. 경계 처리 규칙(배치는 에피소드 밖, 실패해도
`stop_episode` 를 반드시 부른다, 세션은 `finally` 로 닫는다)은 그쪽과 같고, 다른 것은 셋이다.

**① 리셋 뒤 `ready` 복귀를 따로 하지 않는다.** 펑션베이 `reset_scene` 은 씬을 다시 시작하고,
시작 차트가 팔을 `ready` 로 데려가고 그리퍼를 연 뒤에 응답한다(약 10 s). 복귀를 또 넣으면
움직임 없는 연산 하나가 늘 뿐이다.

**② 실패한 회는 그리퍼를 열지 않는다.** Isaac 판은 다음 리셋 전에 손을 비우지만, 펑션베이에서
고정물 밖으로 peg 를 놓으면 r2 씬은 탁자를 통과해 떨어진다(탁자 접촉이 없다). **쥔 채로 다음
`reset_scene` 을 부르면 그대로 복구된다** — 씬을 다시 시작하므로(2026-12-06 실측 10.0 s).

**③ 목적지는 리셋 결과로 정한다.** 레시피 `peg_layout` 은 peg 가 어느 고정물에 꽂혀 시작할지도
뽑아 `in` 으로 돌려준다. 그 반대쪽이 목적지다 — 장면을 다시 읽어 추정하지 않는다.

**이 스크립트만으로는 아무것도 저장되지 않는다.** 경계를 찍을 뿐이고, 담는 것은 따로 떠 있어야
한다 — 워크스페이스의 `./scripts/run_collect_functionbay.sh`(= `rdfpctl collect start
panda_functionbay`)가 수집 계층과 rosbag 을 띄운다.

사용:

    robot-twin-collect-peg --repeat 20
    robot-twin-collect-peg --repeat 20 --seed 100      # 재현 가능한 20회
    robot-twin-collect-peg --repeat 20 -v              # 단계별 진행 · 판정 · 요약까지 본다
    robot-twin-collect-peg --repeat 50 --seed 4000 --perturb-prob 0.5   # 바로잡기 시연
    robot-twin-collect-peg --repeat 50 --seed 7000 --grasp-offset-prob 0.5   # 어긋난 쥐기

**바로잡기 시연**(`--perturb-prob`) — 집기 · 놓기 하강에 일부러 빗나갔다(P) 바로잡는(C) 이동을
끼우고, P 의 `operation_id` 를 metadata `perturbation.masked_operations` 에 남겨 export 가 가리게
한다. Isaac 쌓기 수집(`collect --perturb-prob`)과 같은 `perturb.py` 를 쓰고, 펑션베이 고유의
높이 하한은 `peg_in_hole.pick_detour_plan` · `place_detour_plan` 이 정한다.

**어긋난 쥐기**(`--grasp-offset-prob`) — 집기의 마지막 하강을 peg 중심에서 2~7 mm 비키고 0~5 mm
낮은 자리로 보내(그 이동을 가린다) 바로잡지 않고 쥐고 들어올린다. 정책이 어긋나게 쥔 장면에서도
곧장 들어올리기를 배우게 한다(`perturb.py` 머리말). 같은 `masked_operations` 로 가리므로 export 는
그대로다.

출력 규칙은 `collect` 와 같다 — 기본은 에피소드 머리줄뿐이고, 시작 전에 멈추는 오류는 stderr 로
늘 낸다.
"""

from __future__ import annotations

from typing import Optional, Sequence, TextIO

import argparse
import contextlib
import json
import os
import sys
import urllib.error

from robot_twin_client.client import DEFAULT_BASE_URL, OperationFailed, RobotTwinClient, TwinError
from robot_twin_client.collect import _close_stale_session, _fatal
from robot_twin_client.peg_in_hole import PegInHoleError, move_peg
from robot_twin_client.perturb import EpisodePerturbation, PerturbConfig
from robot_twin_client.stack import iteration_seeds, reset_scene

DEFAULT_TASK_LABEL = 'peg_in_hole'
DEFAULT_SCENE = 'peg_layout'
PEG = 'peg'


def destination_of(placed: list) -> tuple:
    """리셋 결과에서 `(출발 고정물, 목적지 고정물)` 을 고른다.

    peg 의 `in` 이 출발이고, 남은 고정물이 하나여야 목적지가 정해진다.

    Raises:
        ValueError: peg 가 없거나 `in` 이 없거나, 목적지 후보가 하나가 아닐 때.
    """
    by_name = {o['name']: o for o in placed}
    peg = by_name.get(PEG)
    if peg is None or not peg.get('in'):
        raise ValueError(f"scene did not place {PEG!r} in a fixture (placed: {sorted(by_name)})")
    source = peg['in']
    others = sorted(name for name in by_name if name not in (PEG, source))
    if len(others) != 1:
        raise ValueError(f'cannot pick a destination for {PEG!r} from {others}')
    return source, others[0]


def collect_episode(twin: RobotTwinClient, *, scene: str = DEFAULT_SCENE, seed: int = 0,
                    verbose: bool = True, perturb: Optional[PerturbConfig] = None,
                    pause_free: bool = True) -> dict:
    """에피소드 하나를 수집한다. `{'ok', 'seed', 'placed', 'episode', …}` 를 돌려준다.

    **배치는 에피소드 *밖*에서 한다** — 리셋은 팔을 `ready` 로 끌고 가고 peg 를 순간이동시킨다.
    경계 안에 넣으면 그 구간이 학습 레이블이 된다.

    **실패해도 `stop_episode` 를 반드시 부른다.** 열린 채 두면 다음 `start_episode` 가 409 로
    거부되어 그 뒤 회차가 통째로 경계를 잃는다. 실패한 시도도 학습 데이터다 — `outcome=failure`.

    `perturb` 를 주면 섭동하지 않게 뽑힌 에피소드에도 metadata `perturbation` 을 남긴다 — 키가 없는
    옛 에피소드와 "확률로 깨끗하게 모은" 에피소드를 export 가 가를 수 있게.

    `pause_free`(기본)는 다음 동작의 시각을 관측으로 알 수 없는 정지를 시연에서 없앤다 —
    `peg_in_hole` 머리말 "정지 없는 시연". metadata 의 `pause_free` 로 남겨 옛 시연과 가른다.
    """
    perturbation = EpisodePerturbation.for_episode(perturb, seed) if perturb is not None else None
    placed = reset_scene(twin, scene, seed)
    source, destination = destination_of(placed)

    # 세션 경계는 `outputs` 로 부른다 — 동기 연산이라 `run` 은 `FAILED` 를 예외 없이 돌려준다.
    twin.outputs('start_episode')
    result, failure, holding = None, None, False
    try:
        result = move_peg(twin, destination, go_home=False, verbose=verbose,
                          perturbation=perturbation, pause_free=pause_free)
    except PegInHoleError as exc:
        failure, holding = f'{type(exc).__name__}: {exc}', exc.holding
        print(f'    peg 옮기기 중단: {failure}')
    except (KeyError, ValueError, TwinError, OperationFailed, TimeoutError) as exc:
        failure = f'{type(exc).__name__}: {exc}'
        print(f'    peg 옮기기 예외: {failure}')

    # **성공 = 놓기 전에 앉았는지 확인했다**(`place_peg` 가 미착석이면 놓지 않고 예외를 낸다).
    ok = result is not None and bool(result.get('seated'))
    metadata = {'seed': seed, 'scene': scene, 'placed': placed, 'source': source,
                'destination': destination, 'sequence_completed': result is not None,
                'pause_free': pause_free,
                # 들어올림 방식 — 2026-12-20 부터 정지 없는 시연은 첫 15 mm 를 빠르게 올린다.
                'lift': 'fast' if pause_free else 'slow'}
    if result is not None:
        metadata['error_m'] = result['error_m']
    if failure:
        metadata['error'] = failure
        metadata['holding'] = holding
    if perturbation is not None:
        metadata['perturbation'] = perturbation.metadata()
    twin.outputs('stop_episode', {'outcome': 'success' if ok else 'failure', 'metadata': metadata})

    out = {'ok': ok, 'seed': seed, 'placed': placed, 'source': source,
           'destination': destination, 'episode': True}
    if result is not None:
        out['error_m'] = result['error_m']
    if failure:
        out['error'], out['holding'] = failure, holding
    if perturbation is not None:
        out['perturbation'] = metadata['perturbation']
    return out


def collect(twin: RobotTwinClient, *, times: int, task_label: str = DEFAULT_TASK_LABEL,
            scene: str = DEFAULT_SCENE, seed: Optional[int] = None,
            progress: Optional[TextIO] = None, verbose: bool = True,
            perturb: Optional[PerturbConfig] = None, pause_free: bool = True) -> list:
    """세션을 열고 `times` 개의 에피소드를 모은 뒤 닫는다.

    **한 회가 실패해도 멈추지 않는다.** 실패 뒤에 손을 비우지 않는 이유는 머리말 ② — 다음
    회의 `reset_scene` 이 쥔 peg 까지 제자리로 돌린다.
    """
    twin.outputs('start_session', {'task_label': task_label})
    results = []
    try:
        for index, episode_seed in enumerate(iteration_seeds(seed, times), start=1):
            print(f'--- 에피소드 {index}/{times}  seed={episode_seed}', file=progress or sys.stdout,
                  flush=True)
            try:
                result = collect_episode(twin, scene=scene, seed=episode_seed, verbose=verbose,
                                         perturb=perturb, pause_free=pause_free)
            except (KeyError, ValueError, TwinError, OperationFailed, TimeoutError) as exc:
                result = {'ok': False, 'seed': episode_seed, 'episode': False,
                          'error': f'{type(exc).__name__}: {exc}'}
                print(f"    에피소드 경계를 처리하지 못했다: {result['error']}")
            result['index'] = index
            results.append(result)
            _describe(result)
    finally:
        twin.run('stop_session')
    return results


def _describe(result: dict) -> None:
    if not result['ok']:
        print(f"    실패로 기록 — {result.get('error', '시퀀스가 중단됐다')}")
        return
    e = result['error_m']
    print(f"    {result['source']} → {result['destination']} 성공, 삽입 오차 "
          f"({e['x'] * 1000:+.2f}, {e['y'] * 1000:+.2f}, {e['z'] * 1000:+.2f}) mm")


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='Collect FunctionBay peg-in-hole episodes as learning data (session/episode boundaries)')
    parser.add_argument('--url', default=DEFAULT_BASE_URL,
                        help='트윈 서버 루트 URL (http(s)://호스트[:포트])')
    parser.add_argument('--twin-id', default='rdfp01', help='펑션베이 트윈의 id')
    parser.add_argument('--scene', default=DEFAULT_SCENE, help='reset_scene 레시피')
    parser.add_argument('--task-label', default=DEFAULT_TASK_LABEL,
                        help='세션의 모든 에피소드에 붙는 작업 이름')
    parser.add_argument('--seed', type=int, default=None,
                        help='주면 실행 전체가 재현된다 (n 번째는 seed+n-1). 생략하면 무작위')
    parser.add_argument('--repeat', type=int, default=1, metavar='N', help='수집할 에피소드 수')
    perturb = parser.add_argument_group(
        '바로잡기 시연', '집기 · 놓기 하강에 일부러 빗나갔다 바로잡는 이동을 끼운다 '
        '(rdfp_ws docs/learning/fb_바로잡기_시연_수집_설계.md). --perturb-prob 를 주면 켜진다')
    perturb.add_argument('--perturb-prob', type=float, default=None, metavar='P',
                         help='집기 · 놓기 단계마다 섭동할 확률 (0~1). 생략하면 끈다')
    perturb.add_argument('--perturb-min-mm', type=float, default=5.0,
                         help='가로 변위 크기의 하한 (mm)')
    perturb.add_argument('--perturb-max-mm', type=float, default=35.0,
                         help='가로 변위 크기의 상한 (mm)')
    perturb.add_argument('--perturb-yaw-deg', type=float, default=6.0,
                         help='yaw 섭동의 최대 크기 (°)')
    grasp = parser.add_argument_group(
        '어긋난 쥐기', '집기의 마지막 하강을 peg 중심에서 비킨 자리로 보내(가린다) 바로잡지 않고 쥐고 '
        '들어올린다. --grasp-offset-prob 를 주면 켜진다. --perturb-prob 와 함께 쓸 수 있다')
    grasp.add_argument('--grasp-offset-prob', type=float, default=None, metavar='P',
                       help='에피소드마다 어긋나게 쥘 확률 (0~1). 생략하면 끈다')
    grasp.add_argument('--grasp-offset-min-mm', type=float, default=2.0,
                       help='쥐는 자리 가로 변위 크기의 하한 (mm)')
    grasp.add_argument('--grasp-offset-max-mm', type=float, default=7.0,
                       help='쥐는 자리 가로 변위 크기의 상한 (mm)')
    grasp.add_argument('--grasp-offset-low-mm', type=float, default=5.0,
                       help='쥐는 높이보다 낮게 쥐는 양의 상한 (mm)')
    parser.add_argument('--keep-pauses', action='store_true',
                        help='정착 대기 · 쥔 뒤 대기를 남긴다 (2026-12-18 이전 시연과 같은 동작). '
                             '기본은 정지 없는 시연')
    parser.add_argument('--summary-json', metavar='PATH',
                        help='회차별 결과를 JSON 으로 남긴다 (seed·배치·판정)')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='단계별 진행 · 판정 · 요약까지 출력한다 (기본은 에피소드 머리줄만)')
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    progress = sys.stdout
    with contextlib.ExitStack() as stack:
        if not args.verbose:
            stack.enter_context(contextlib.redirect_stdout(stack.enter_context(open(os.devnull, 'w'))))
        return _run(args, progress)


def _run(args: argparse.Namespace, progress: TextIO) -> int:
    twin = RobotTwinClient(base_url=args.url, twin_id=args.twin_id, agent='robot-twin-collect-peg')
    try:
        health = twin.health()
    except urllib.error.URLError as exc:
        _fatal(f'트윈에 연결하지 못했다 ({twin.base}): {exc.reason}')
        return 1
    if health['move_group'] != 'READY':
        _fatal(f"move_group 미준비: {health.get('move_group_error')}")
        return 1
    # 고정물은 펑션베이 트윈만 낸다 — `robot-twin-peg` 와 같은 기준(능력)으로 본다.
    meta = twin.meta()
    if 'fixtures' not in meta.get('variables', []):
        _fatal(f"이 트윈은 고정물(`fixtures` 변수)을 내지 않는다 (backend: {meta.get('backend')}) — "
               '펑션베이 트윈이 필요하다')
        return 1
    if args.repeat < 1:
        _fatal('--repeat 은 1 이상이어야 한다')
        return 2
    perturb = None
    if args.perturb_prob is not None or args.grasp_offset_prob is not None:
        # 어긋난 쥐기만 켜면 바로잡기 확률은 0 이다 — 난수는 그래도 뽑아 seed 재현성이 같다.
        try:
            perturb = PerturbConfig(prob=args.perturb_prob or 0.0,
                                    min_offset_m=args.perturb_min_mm / 1000.0,
                                    max_offset_m=args.perturb_max_mm / 1000.0,
                                    max_yaw_deg=args.perturb_yaw_deg,
                                    grasp_offset_prob=args.grasp_offset_prob or 0.0,
                                    grasp_offset_min_m=args.grasp_offset_min_mm / 1000.0,
                                    grasp_offset_max_m=args.grasp_offset_max_mm / 1000.0,
                                    grasp_offset_max_low_m=args.grasp_offset_low_mm / 1000.0)
        except ValueError as exc:
            _fatal(f'섭동 설정이 잘못됐다: {exc}')
            return 2
    # **세션 변수가 없으면 수집 계층이 안 떠 있는 것이다** — 그대로 돌면 경계만 찍히고 아무것도
    # 저장되지 않는다.
    if health.get('variables', {}).get('session_state') not in ('OK', None):
        _fatal(f"session_state 를 읽을 수 없다 ({health['variables'].get('session_state')}) — "
               'run_collect_functionbay.sh(rdfp_collect)가 떠 있는지 본다')
        return 1

    try:
        _close_stale_session(twin)
        results = collect(twin, times=args.repeat, task_label=args.task_label, scene=args.scene,
                          seed=args.seed, progress=progress, verbose=True, perturb=perturb,
                          pause_free=not args.keep_pauses)
    except TwinError as exc:
        _fatal(f'거절됨: {exc}')
        return 1
    except OperationFailed as exc:
        _fatal(f'세션 연산 실패: {exc}')
        return 1
    except KeyboardInterrupt:
        _fatal('\n중단됨 — 세션은 닫았다')
        return 130

    good = [r for r in results if r['ok']]
    recorded = [r for r in results if r.get('episode')]
    print(f'\n{len(results)} 회 중 에피소드 {len(recorded)} 건 기록, 작업 성공 {len(good)} 건')
    if perturb is not None:
        records = [r['perturbation'] for r in recorded if r.get('perturbation')]
        perturbed = [p for p in records if p['masked_operations']]
        incomplete = [p for p in records if not p['complete']]
        print(f'섭동 에피소드 {len(perturbed)} 건 (가릴 연산 '
              f'{sum(len(p["masked_operations"]) for p in perturbed)} 개), 기록 미완 {len(incomplete)} 건')
        offset = [p for p in records if p.get('grasp')]
        if perturb.grasp_offset_prob > 0:
            print(f'어긋난 쥐기 {len(offset)} 건')
    if len(good) != len(results):
        print('실패한 회의 seed: ' + ', '.join(str(r['seed']) for r in results if not r['ok']))
    missing = [r for r in results if not r.get('episode')]
    if missing:
        print('에피소드를 남기지 못한 회의 seed: ' + ', '.join(str(r['seed']) for r in missing))
    if args.summary_json:
        with open(args.summary_json, 'w', encoding='utf-8') as handle:
            json.dump(results, handle, ensure_ascii=False, indent=2)
        print(f'요약: {args.summary_json}')
    # 작업 실패 에피소드는 정상적인 학습 데이터라 0 이다. 에피소드가 빠진 회차가 있으면 1.
    return 1 if missing else 0


if __name__ == '__main__':
    raise SystemExit(main())
