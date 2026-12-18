"""학습된 peg-in-hole 정책을 펑션베이에서 **평가한다** — 쌓기 평가(`evaluate`)의 펑션베이 판이다.

    ┌─ reset_scene(peg_layout, seed) ─ 그리퍼 열기 ─ [start_episode]
    │     ─ set_policy_active(true) ─ 지켜보기(성공 · 시간 제한 · 정책 꺼짐)
    │     ─ set_policy_active(false) ─ 가라앉기 ─ 판정 ─ [stop_episode]
    └──────────────────────────── N 회 ─────────────────────────────

정책을 켜고 끄고 지켜보는 틀은 `evaluate` 와 같고(같은 함수를 쓴다), 다른 것은 셋이다.

**① 리셋 뒤 `ready` 복귀를 따로 하지 않는다.** 펑션베이 `reset_scene` 은 씬을 다시 시작하고
시작 차트가 팔을 `ready` 로, 그리퍼를 열린 상태로 둔 뒤 응답한다 — 수집(`collect_peg`)과 같은
출발점이다.

**② 목적지는 리셋 결과로 정한다** (`collect_peg.destination_of`). peg 가 꽂혀 시작한 고정물의
반대쪽이다.

**③ 성공 = peg 가 목적지에 앉았고 그리퍼를 놓았다.** 앉음은 수집의 판정과 같은 높이 기준
(`SEAT_TOL`)에 수평 어긋남 · 기울기를 더한다 — 입구 위에 떠 있거나 옆 고정물에 꽂힌 것을 앉은
것으로 세지 않는다. 쥔 채로 구멍에 넣고 멈춘 것은 성공이 아니다(놓기까지가 작업이다).

떠 있어야 하는 것:

    펑션베이 로봇 스택 · 트윈(rdfp01)
    ./scripts/run_act_inference.sh --checkpoint <dir>                                 P1
    ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_functionbay   P2

사용:

    robot-twin-eval-peg --repeat 20 --seed 900000 --exclude-seeds peg50*.json -v
"""

from __future__ import annotations

from typing import Callable, Optional, Sequence, TextIO

import argparse
import contextlib
import json
import math
import os
import sys
import time
import urllib.error

from robot_twin_client.client import (DEFAULT_BASE_URL, OperationFailed, RobotTwinClient, TwinError,
                                      WrongBackend, require_backend)
from robot_twin_client.collect_peg import DEFAULT_SCENE, destination_of
from robot_twin_client.evaluate import (DEFAULT_ENABLE_RETRY_SEC, DEFAULT_POLL_SEC,
                                        DEFAULT_SETTLE_SEC, DEFAULT_STABLE_SEC,
                                        DEFAULT_TIMEOUT_SEC, DEMONSTRATION_SOURCE,
                                        PolicyUnavailable, _open_gripper, disable_policy,
                                        enable_policy, eval_seeds, gripper_goal,
                                        load_excluded_seeds, policy_running, summarize)
from robot_twin_client.peg_in_hole import SEAT_TOL, tilt_deg, where_is_peg
from robot_twin_client.stack import reset_scene

DEFAULT_TASK_LABEL = 'eval_peg_in_hole'
#: 앉았다고 볼 수평 어긋남(m). 보어 반경 여유가 0.50 mm 라 앉은 peg 는 그 안에 있다 — 판정은
#: 앉음을 가르는 것이지 정밀도를 재는 것이 아니므로 넉넉히 둔다(입구 위에 떠 있는 것은 높이가 거른다).
SEATED_LATERAL_M = 0.002
#: 앉았다고 볼 기울기 상한(°). 보어에 들어간 peg 는 1° 남짓을 넘지 못한다.
SEATED_TILT_DEG = 5.0


def judge_peg(twin: RobotTwinClient, destination: str) -> dict:
    """지금 상태의 판정 — 목적지에 앉았는가 · 그리퍼를 놓았는가."""
    obj, fixtures, where = where_is_peg(twin)
    if destination not in fixtures:
        raise KeyError(f'fixture {destination!r} not found (have {sorted(fixtures)})')
    entry = fixtures[destination]['entry_point']
    p = obj['pose']['position']
    lateral = math.hypot(p['x'] - entry['x'], p['y'] - entry['y'])
    height = p['z'] - entry['z']
    tilt = tilt_deg(obj)
    seated = (where == destination and lateral <= SEATED_LATERAL_M and abs(height) < SEAT_TOL
              and tilt <= SEATED_TILT_DEG)
    goal = gripper_goal(twin)
    check = {'where': where, 'seated': seated, 'lateral_m': lateral, 'height_m': height,
             'tilt_deg': tilt, 'peg': {'x': p['x'], 'y': p['y'], 'z': p['z']}}
    return {'check': check, 'gripper': goal, 'success': seated and goal == 'open'}


def watch_peg(twin: RobotTwinClient, destination: str, *, timeout_sec: float, stable_sec: float,
              poll_sec: float, clock: Callable[[], float] = time.monotonic,
              sleep: Callable[[float], None] = time.sleep) -> dict:
    """정책이 도는 동안 기다린다 — `evaluate.watch` 와 같은 규칙에 peg 판정을 쓴다."""
    start = clock()
    since: Optional[float] = None
    first_success: Optional[float] = None
    while True:
        now = clock()
        elapsed = now - start
        if elapsed >= timeout_sec:
            return {'stop': 'timeout', 'elapsed_sec': elapsed, 'first_success_sec': first_success}
        if policy_running(twin) is False:
            return {'stop': 'policy_inactive', 'elapsed_sec': elapsed,
                    'first_success_sec': first_success}
        try:
            success = judge_peg(twin, destination)['success']
        except Exception:                                      # noqa: BLE001 — 다음 주기에 다시 본다
            success = False
        if success:
            if since is None:
                since = now
                if first_success is None:
                    first_success = elapsed
            if now - since >= stable_sec:
                return {'stop': 'success', 'elapsed_sec': elapsed,
                        'first_success_sec': first_success}
        else:
            since = None
        sleep(poll_sec)


def evaluate_peg_episode(twin: RobotTwinClient, *, scene: str = DEFAULT_SCENE, seed: int = 0,
                         record: bool = False, checkpoint: Optional[str] = None,
                         timeout_sec: float = DEFAULT_TIMEOUT_SEC,
                         stable_sec: float = DEFAULT_STABLE_SEC,
                         settle_sec: float = DEFAULT_SETTLE_SEC, poll_sec: float = DEFAULT_POLL_SEC,
                         enable_retry_sec: float = DEFAULT_ENABLE_RETRY_SEC,
                         clock: Callable[[], float] = time.monotonic,
                         sleep: Callable[[float], None] = time.sleep) -> dict:
    """한 회를 평가한다. **정책은 반드시 끈다** — 켠 채로 다음 `reset_scene` 을 부르면 팔을 두고 싸운다.

    Raises:
        PolicyUnavailable: 정책을 켤 수 없을 때(평가를 멈출 일이다).
    """
    placed = reset_scene(twin, scene, seed)
    source, destination = destination_of(placed)
    base = {'seed': seed, 'placed': placed, 'source': source, 'destination': destination}

    open_error = _open_gripper(twin)
    if open_error:
        return {'ok': False, 'episode': False, **base,
                'error': f'그리퍼를 열지 못했다 — 정책을 켜지 않는다: {open_error}'}

    if record:
        twin.outputs('start_episode')
    error = None
    stop: dict = {'stop': 'not_started', 'elapsed_sec': 0.0, 'first_success_sec': None}
    try:
        enable_policy(twin, retry_sec=enable_retry_sec, clock=clock, sleep=sleep)
        stop = watch_peg(twin, destination, timeout_sec=timeout_sec, stable_sec=stable_sec,
                         poll_sec=poll_sec, clock=clock, sleep=sleep)
    except PolicyUnavailable as exc:
        error = str(exc)
        raise
    finally:
        disable_error = disable_policy(twin)
        if error is None and disable_error:
            error = f'정책을 끄지 못했다: {disable_error}'
        verdict = None
        if error is None:
            sleep(settle_sec)
            try:
                verdict = judge_peg(twin, destination)
            except (TwinError, OperationFailed, KeyError, RuntimeError) as exc:
                error = f'판정 실패: {type(exc).__name__}: {exc}'
        ok = bool(verdict and verdict['success'])
        result = {'ok': ok, 'episode': record, **base, **stop}
        if verdict is not None:
            result['check'] = verdict['check']
            result['gripper'] = verdict['gripper']
        if error:
            result['error'] = error
        if record:
            _close_episode(twin, result, scene=scene, checkpoint=checkpoint)
    return result


def _close_episode(twin: RobotTwinClient, result: dict, *, scene: str,
                   checkpoint: Optional[str]) -> None:
    """평가 회차를 에피소드로 닫는다 — 실패여도 반드시 닫는다(열린 채면 다음 회가 409 다)."""
    metadata = {'seed': result['seed'], 'scene': scene, 'placed': result['placed'],
                'source': result['source'], 'destination': result['destination'],
                'demonstration_source': DEMONSTRATION_SOURCE,
                'eval': {'checkpoint': checkpoint, 'stop': result.get('stop'),
                         'elapsed_sec': result.get('elapsed_sec'),
                         'first_success_sec': result.get('first_success_sec'),
                         'gripper': result.get('gripper')}}
    if 'check' in result:
        metadata['check'] = result['check']
    if 'error' in result:
        metadata['error'] = result['error']
    try:
        twin.outputs('stop_episode', {'outcome': 'success' if result['ok'] else 'failure',
                                      'metadata': metadata})
    except (TwinError, OperationFailed) as exc:
        result['episode'] = False
        result.setdefault('error', f'에피소드를 닫지 못했다: {exc}')


def evaluate_peg(twin: RobotTwinClient, *, seeds: Sequence[int], record: bool = False,
                 task_label: str = DEFAULT_TASK_LABEL, progress: Optional[TextIO] = None,
                 **kwargs) -> list:
    """`seeds` 마다 한 회씩 평가한다. 한 회가 실패해도 이어 가고, 정책을 못 켜면 멈춘다.

    실패한 회 뒤에 손을 비우지 않는다 — 고정물 밖에서 놓으면 peg 가 떨어질 수 있고, 다음
    `reset_scene` 이 씬을 다시 시작해 쥔 peg 까지 제자리로 돌린다(`collect_peg` ②).
    """
    out = progress or sys.stdout
    results: list = []
    disable_policy(twin)
    if record:
        twin.outputs('start_session', {'task_label': task_label})
    try:
        for index, seed in enumerate(seeds, start=1):
            print(f'--- 평가 {index}/{len(seeds)}  seed={seed}', file=out, flush=True)
            try:
                result = evaluate_peg_episode(twin, seed=seed, record=record, **kwargs)
            except PolicyUnavailable as exc:
                results.append({'ok': False, 'seed': seed, 'index': index, 'episode': False,
                                'error': str(exc)})
                print(f'    {exc} — 평가를 멈춘다', file=out, flush=True)
                break
            except (KeyError, ValueError, TwinError, OperationFailed, TimeoutError) as exc:
                result = {'ok': False, 'seed': seed, 'episode': False,
                          'error': f'{type(exc).__name__}: {exc}'}
            result['index'] = index
            results.append(result)
            print(f'    {verdict_line(result)}', file=out, flush=True)
    finally:
        disable_policy(twin)
        if record:
            twin.run('stop_session')
    return results


def verdict_line(result: dict) -> str:
    if 'check' not in result:
        return f"판정 없음 — {result.get('error', '알 수 없는 이유')}"
    c = result['check']
    verdict = '성공' if result['ok'] else '실패'
    return (f"{verdict} ({result.get('stop')}, {result.get('elapsed_sec', 0.0):.1f} s) "
            f"{result.get('source')} → {result.get('destination')} — peg 위치 {c['where'] or '고정물 밖'}, "
            f"수평 {c['lateral_m'] * 1000:.1f} mm, 높이 {c['height_m'] * 1000:+.1f} mm, "
            f"기울기 {c['tilt_deg']:.1f}°, 그리퍼 {result.get('gripper')}")


# ----- 명령줄 ---------------------------------------------------------------------

def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Evaluate a learned peg-in-hole policy on the '
                                                 'FunctionBay twin')
    parser.add_argument('--url', default=DEFAULT_BASE_URL,
                        help='트윈 서버 루트 URL (http(s)://호스트[:포트])')
    parser.add_argument('--twin-id', default='rdfp01', help='펑션베이 트윈의 id')
    parser.add_argument('--scene', default=DEFAULT_SCENE, help='reset_scene 레시피')
    parser.add_argument('--seed', type=int, default=None,
                        help='첫 seed — 주면 재현된다(1 씩 늘린다). 생략하면 무작위')
    parser.add_argument('--repeat', type=int, default=10, metavar='N', help='평가 회차 수')
    parser.add_argument('--exclude-seeds', metavar='PATH', nargs='+', action='extend', default=[],
                        help='학습에 쓴 seed 파일 — 여럿을 줄 수 있다. '
                             'collect-peg --summary-json 출력 또는 한 줄에 하나')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_SEC,
                        help='회차당 정책 시간 제한(초, 벽시계)')
    parser.add_argument('--stable-sec', type=float, default=DEFAULT_STABLE_SEC,
                        help='성공 조건이 이만큼 이어지면 일찍 끝낸다')
    parser.add_argument('--settle-sec', type=float, default=DEFAULT_SETTLE_SEC,
                        help='정책을 끈 뒤 판정까지 기다리는 시간')
    parser.add_argument('--poll-sec', type=float, default=DEFAULT_POLL_SEC)
    parser.add_argument('--record', action='store_true',
                        help='회차를 에피소드로 남긴다 (수집 계층 · rosbag 이 떠 있어야 한다 — '
                             '학습용 데이터 루트와 분리)')
    parser.add_argument('--task-label', default=DEFAULT_TASK_LABEL)
    parser.add_argument('--checkpoint', help='결과와 에피소드 metadata 에 남길 체크포인트 이름')
    parser.add_argument('--summary-json', metavar='PATH', help='회차별 결과와 요약을 JSON 으로')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='단계별 진행까지 출력한다 (기본은 회차 머리줄 · 판정 · 요약)')
    return parser.parse_args(argv)


def _fatal(message: str) -> None:
    print(message, file=sys.stderr, flush=True)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    progress = sys.stdout
    with contextlib.ExitStack() as stack:
        if not args.verbose:
            stack.enter_context(contextlib.redirect_stdout(stack.enter_context(open(os.devnull, 'w'))))
        return _run(args, progress)


def _run(args: argparse.Namespace, progress: TextIO) -> int:
    if args.repeat < 1:
        _fatal('--repeat 은 1 이상이어야 한다')
        return 2
    exclude: set = set()
    for path in args.exclude_seeds:
        try:
            exclude |= load_excluded_seeds(path)
        except (OSError, ValueError) as exc:
            _fatal(f'--exclude-seeds 를 읽지 못했다: {exc}')
            return 2
    twin = RobotTwinClient(base_url=args.url, twin_id=args.twin_id, agent='robot-twin-eval-peg')
    try:
        health = twin.health()
    except urllib.error.URLError as exc:
        _fatal(f'트윈에 연결하지 못했다 ({twin.base}): {exc.reason}')
        return 1
    if health['move_group'] != 'READY':
        _fatal(f"move_group 미준비: {health.get('move_group_error')}")
        return 1
    try:
        require_backend(twin, 'panda_functionbay', purpose='peg-in-hole 평가')
    except WrongBackend as exc:
        _fatal(str(exc))
        return 1
    if 'set_policy_active' not in {op.get('name') for op in twin.operations()}:
        _fatal('트윈에 set_policy_active 연산이 없다 — rdfp_ws 를 갱신하고 트윈을 다시 띄운다')
        return 1
    if args.record and health.get('variables', {}).get('session_state') not in ('OK', None):
        _fatal(f"session_state 를 읽을 수 없다 ({health['variables'].get('session_state')}) — "
               '--record 에는 수집 계층이 떠 있어야 한다')
        return 1

    seeds = eval_seeds(args.seed, args.repeat, frozenset(exclude))
    if exclude:
        print(f'학습 seed {len(exclude)} 개를 건너뛴다', file=progress, flush=True)
    try:
        results = evaluate_peg(twin, seeds=seeds, record=args.record, task_label=args.task_label,
                               progress=progress, scene=args.scene, checkpoint=args.checkpoint,
                               timeout_sec=args.timeout, stable_sec=args.stable_sec,
                               settle_sec=args.settle_sec, poll_sec=args.poll_sec)
    except (TwinError, OperationFailed) as exc:
        _fatal(f'평가를 진행하지 못했다: {exc}')
        return 1
    except KeyboardInterrupt:
        _fatal('\n중단됨 — 정책을 끄고 세션을 닫았다')
        return 130

    summary = summarize(results)
    rate = summary['success_rate']
    print(f"\n{summary['rounds']} 회 중 판정 {summary['judged']} 회, 성공 {summary['success']} 회"
          + (f' ({rate * 100:.0f} %)' if rate is not None else '')
          + f"  끝난 까닭 {summary['stops']}", file=progress, flush=True)
    if summary['median_time_to_success_sec'] is not None:
        print(f"성공까지 걸린 시간 중앙값 {summary['median_time_to_success_sec']:.1f} s",
              file=progress, flush=True)
    if args.summary_json:
        with open(args.summary_json, 'w', encoding='utf-8') as handle:
            json.dump({'checkpoint': args.checkpoint, 'summary': summary, 'results': results},
                      handle, ensure_ascii=False, indent=2)
        print(f'요약: {args.summary_json}', file=progress, flush=True)
    return 1 if summary['judged'] != summary['rounds'] else 0
