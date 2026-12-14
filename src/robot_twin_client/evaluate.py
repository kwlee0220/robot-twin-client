"""학습된 쌓기 정책을 **평가한다** — 수집 루프와 같은 틀에서 팔을 정책이 움직인다.

    ┌─ reset_scene(seed) ─ return_home ─ 그리퍼 열기 ─ [start_episode]
    │     ─ set_policy_active(true) ─ 지켜보기(성공 · 시간 제한 · 정책 꺼짐)
    │     ─ set_policy_active(false) ─ 가라앉기 ─ verify_stacked ─ [stop_episode]
    └──────────────────────────── N 회 ─────────────────────────────

설계: rdfp_ws `docs/learning/추론기_배치_스택_구성.md` §8.

**정책은 트윈 밖의 추론 노드(P1)와 어댑터(P2)가 돌린다.** 이 스크립트는 트윈의
`set_policy_active` 로 켜고 끄며 `policy_active` · `scene_objects` · `gripper_state` 를 볼
뿐이다 — 그래서 수집 루프처럼 **ROS 의존이 없다.** 떠 있어야 하는 것:

    Isaac 로봇 스택 · 트윈(panda01)
    ./scripts/run_act_inference.sh --checkpoint <dir>                       P1
    ros2 run robot_control joint_target_adapter_node --ros-args -p backend:=panda_isaac   P2

**성공 = 얹혔고(`verify_stacked`) 그리퍼를 놓았다.** 쥔 채로 블록이 실린더 높이에 떠 있어도
얹힌 것으로 보일 수 있어, 놓은 것까지 작업으로 본다. 판정은 정책을 끄고 물체가 가라앉은 뒤에
한다. 지켜보는 동안 같은 조건이 `--stable-sec` 이어지면 시간 제한 전에 끝낸다.

**정책을 켜기 전에 그리퍼를 연다.** 학습 에피소드에서 그리퍼가 닫혀 있는 것(폭 0)은 첫
프레임 한 번뿐이고 곧바로 열렸다 — 닫힌 채로 켜면 정책이 이미 쥐었다고 보고 첫 프레임부터
`grasp` 를 내어 팔이 허공에서 멈췄다(2026-12-13 Isaac 실측: Isaac 을 막 띄운 직후가 그
상태다). 열지 못하면 정책을 켜지 않는다.

**평가 seed 는 학습에 쓰지 않은 것이어야 한다.** `--exclude-seeds` 로 수집에 쓴 seed 목록을
주면 건너뛴다(수집의 `--summary-json` 출력이나 한 줄에 하나씩 적은 파일). 수집을 여러 번
나눠 돌렸으면 파일을 모두 준다(`--exclude-seeds a.json b.json` 또는 `collect_*.json`).

**`--record` 면 회차를 에피소드로 남긴다** — 수집 계층과 rosbag 이 떠 있어야 하고,
**학습용 데이터 루트와 다른 곳에 담는다**(`run_collect_isaac.sh --data-root … --recordings-dir …`,
절차는 설계 문서 §8.1). 에피소드 metadata 의 `demonstration_source` 는 `policy` 다 — 트윈의
기본값(`twin`)으로 두면 시연으로 섞인다. export 는 `policy` 를 이름으로 적지 않으면 뺀다.

사용:

    robot-twin-eval --repeat 20 --seed 900000 --exclude-seeds /data/rdfp/collect_summaries/*.json
    robot-twin-eval --repeat 20 --checkpoint act_v1 --summary-json eval.json -v
"""

from __future__ import annotations

from typing import Callable, Optional, Sequence

import argparse
import contextlib
import json
import os
import random
import sys
import time
import urllib.error
from typing import TextIO

from robot_twin_client.client import (DEFAULT_BASE_URL, OperationFailed, RobotTwinClient, TwinError,
                                      WrongBackend, require_backend)
from robot_twin_client.ops import set_gripper
from robot_twin_client.pick_n_place import return_home
from robot_twin_client.stack import DEFAULT_SCENE, reset_scene, verify_stacked

DEFAULT_TASK_LABEL = 'eval_stack_block_on_cylinder'
#: 정책이 한 회에 쓸 수 있는 시간(초, 벽시계). 추론 노드의 `max_duration_sec`(기본 60)보다 길면
#: 노드가 먼저 끈다 — 그 회는 `policy_inactive` 로 끝난다.
DEFAULT_TIMEOUT_SEC = 60.0
#: 성공 조건이 이만큼 이어지면 일찍 끝낸다 — 놓는 순간의 흔들림을 성공으로 세지 않는다.
DEFAULT_STABLE_SEC = 1.5
#: 정책을 끈 뒤 판정까지 기다리는 시간 — 놓은 블록이 가라앉는다.
DEFAULT_SETTLE_SEC = 1.0
DEFAULT_POLL_SEC = 0.5
#: 켜기가 PRECONDITION_FAILED 로 거절될 때 다시 부르는 시간 — 노드가 카메라 주기를 재는 중이면
#: 몇 초 뒤 켜진다. 규약 불일치는 계속 거절되므로 이 시간이 지나면 평가를 멈춘다.
DEFAULT_ENABLE_RETRY_SEC = 15.0
#: 정책의 출처 — 에피소드 metadata 의 `demonstration_source`.
DEMONSTRATION_SOURCE = 'policy'


class PolicyUnavailable(Exception):
    """정책을 켤 수 없다 — 모든 회차가 같은 이유로 실패하므로 평가를 멈춘다."""


# ----- seed ---------------------------------------------------------------------

def load_excluded_seeds(path: str) -> set:
    """학습에 쓴 seed 를 읽는다.

    JSON 이면 정수 목록이나 `robot-twin-collect --summary-json` 출력(`seed` 키가 있는 dict 목록),
    아니면 한 줄에 하나씩 적은 정수다(빈 줄 · `#` 주석은 건너뛴다).
    """
    with open(path, 'r', encoding='utf-8') as handle:
        text = handle.read()
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        seeds = set()
        for line in text.splitlines():
            line = line.split('#', 1)[0].strip()
            if line:
                seeds.add(int(line))
        return seeds
    if isinstance(data, int) and not isinstance(data, bool):
        # 한 줄짜리 텍스트 파일(`104`)도 JSON 정수로 읽힌다 — seed 하나로 받는다.
        return {data}
    if not isinstance(data, list):
        raise ValueError(f'{path}: expected a JSON list, got {type(data).__name__}')
    seeds = set()
    for item in data:
        value = item.get('seed') if isinstance(item, dict) else item
        if value is not None:
            seeds.add(int(value))
    return seeds


def eval_seeds(seed: Optional[int], times: int, exclude: frozenset = frozenset()) -> list:
    """평가 seed 를 `times` 개 만든다 — 학습에 쓴 것(`exclude`)은 건너뛴다.

    `seed` 를 주면 거기서부터 1 씩 늘려 가며(재현된다), 안 주면 무작위로 뽑는다.
    """
    seeds: list = []
    if seed is None:
        while len(seeds) < times:
            value = random.randrange(1 << 30)
            if value not in exclude and value not in seeds:
                seeds.append(value)
        return seeds
    value = seed
    while len(seeds) < times:
        if value not in exclude:
            seeds.append(value)
        value += 1
    return seeds


# ----- 정책 스위치 ----------------------------------------------------------------

def set_policy(twin: RobotTwinClient, active: bool) -> dict:
    """정책을 켜거나 끈다 (트윈 `set_policy_active`)."""
    return twin.outputs('set_policy_active', {'active': active})


def enable_policy(twin: RobotTwinClient, *, retry_sec: float = DEFAULT_ENABLE_RETRY_SEC,
                  clock: Callable[[], float] = time.monotonic,
                  sleep: Callable[[float], None] = time.sleep) -> dict:
    """정책을 켠다. 거절(PRECONDITION_FAILED)은 `retry_sec` 동안 다시 부른다.

    Raises:
        PolicyUnavailable: 끝내 켜지 못했을 때 — 노드가 없거나 규약이 어긋났다.
    """
    deadline = clock() + retry_sec
    while True:
        try:
            return set_policy(twin, True)
        except OperationFailed as exc:
            if exc.code == 'PRECONDITION_FAILED' and clock() < deadline:
                print(f'    정책이 아직 안 켜진다 — 다시 부른다: {exc}')
                sleep(1.0)
                continue
            raise PolicyUnavailable(f'정책을 켜지 못했다: {exc}') from exc
        except TwinError as exc:
            raise PolicyUnavailable(f'정책을 켜지 못했다: {exc}') from exc


def disable_policy(twin: RobotTwinClient) -> Optional[str]:
    """정책을 끈다. 실패하면 그 사유를 돌려준다(예외를 올리지 않는다 — 정리 경로다)."""
    try:
        set_policy(twin, False)
    except Exception as exc:                                   # noqa: BLE001
        print(f'    정책을 끄지 못했다: {exc}')
        return f'{type(exc).__name__}: {exc}'
    return None


def policy_running(twin: RobotTwinClient) -> Optional[bool]:
    """`policy_active` 값. 읽을 수 없으면 `None`(노드가 없거나 아직 안 냈다)."""
    body = twin.read_raw('policy_active')
    if body.get('quality') != 'OK':
        return None
    value = body.get('value')
    return bool(value.get('data')) if isinstance(value, dict) else bool(value)


def gripper_goal(twin: RobotTwinClient) -> Optional[str]:
    """그리퍼의 마지막 명령 심볼(`open` · `close` · `grasp`). 읽을 수 없으면 `None`."""
    body = twin.read_raw('gripper_state')
    if body.get('quality') != 'OK':
        return None
    return (body.get('value') or {}).get('goal') or None


def _judge(twin: RobotTwinClient, source: str, base: str) -> dict:
    """지금 상태의 판정 — 얹혔는가 · 놓았는가."""
    check = verify_stacked(twin, source, base)
    goal = gripper_goal(twin)
    return {'check': check, 'gripper': goal,
            'success': bool(check['stacked']) and goal == 'open'}


# ----- 지켜보기 ------------------------------------------------------------------

def watch(twin: RobotTwinClient, source: str, base: str, *, timeout_sec: float,
          stable_sec: float, poll_sec: float, clock: Callable[[], float] = time.monotonic,
          sleep: Callable[[float], None] = time.sleep) -> dict:
    """정책이 도는 동안 기다린다. 끝난 까닭과 걸린 시간을 돌려준다.

    끝나는 경우: 성공 조건이 `stable_sec` 이어졌다(`success`), 시간 제한(`timeout`), 노드가 정책을
    껐다(`policy_inactive` — 켜진 시간 상한이거나 노드가 죽었다).
    """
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
            success = _judge(twin, source, base)['success']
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


# ----- 회차 ----------------------------------------------------------------------

def evaluate_episode(twin: RobotTwinClient, source_name: str, base_name: str, *,
                     scene: str = DEFAULT_SCENE, seed: int = 0, home: Optional[str] = 'ready',
                     record: bool = False, checkpoint: Optional[str] = None,
                     timeout_sec: float = DEFAULT_TIMEOUT_SEC,
                     stable_sec: float = DEFAULT_STABLE_SEC,
                     settle_sec: float = DEFAULT_SETTLE_SEC, poll_sec: float = DEFAULT_POLL_SEC,
                     enable_retry_sec: float = DEFAULT_ENABLE_RETRY_SEC,
                     clock: Callable[[], float] = time.monotonic,
                     sleep: Callable[[float], None] = time.sleep) -> dict:
    """한 회를 평가한다. `{'ok', 'seed', 'placed', 'stop', 'elapsed_sec', 'check', …}` 를 돌려준다.

    **배치 · 복귀 · 그리퍼 열기는 정책을 켜기 전에** 끝낸다(수집과 같다 — 학습한 에피소드도
    그 뒤에서 시작했다). 그리퍼 열기는 녹화(`start_episode`)보다도 앞이다.
    **정책은 반드시 끈다** — 켠 채로 다음 `reset_scene` · `return_home` 을 부르면 팔을 두고 싸운다.

    Raises:
        PolicyUnavailable: 정책을 켤 수 없을 때(평가를 멈출 일이다).
    """
    placed = reset_scene(twin, scene, seed)
    names = {o['name'] for o in placed}
    for name in (source_name, base_name):
        if name not in names:
            raise KeyError(f"scene {scene!r} does not place {name!r} (places: {sorted(names)})")

    if home and not return_home(twin, home):
        return {'ok': False, 'seed': seed, 'placed': placed, 'episode': False,
                'error': f"'{home}' 복귀 실패 — 정책을 켜지 않는다"}

    open_error = _open_gripper(twin)
    if open_error:
        return {'ok': False, 'seed': seed, 'placed': placed, 'episode': False,
                'error': f'그리퍼를 열지 못했다 — 정책을 켜지 않는다: {open_error}'}

    if record:
        twin.outputs('start_episode')
    error = None
    stop: dict = {'stop': 'not_started', 'elapsed_sec': 0.0, 'first_success_sec': None}
    try:
        enable_policy(twin, retry_sec=enable_retry_sec, clock=clock, sleep=sleep)
        stop = watch(twin, source_name, base_name, timeout_sec=timeout_sec,
                     stable_sec=stable_sec, poll_sec=poll_sec, clock=clock, sleep=sleep)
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
                verdict = _judge(twin, source_name, base_name)
            except (TwinError, OperationFailed, KeyError, RuntimeError) as exc:
                error = f'판정 실패: {type(exc).__name__}: {exc}'
        ok = bool(verdict and verdict['success'])
        result = {'ok': ok, 'seed': seed, 'placed': placed, 'episode': record, **stop}
        if verdict is not None:
            result['check'] = verdict['check']
            result['gripper'] = verdict['gripper']
        if error:
            result['error'] = error
        if record:
            _close_episode(twin, result, scene=scene, source=source_name, base=base_name,
                           checkpoint=checkpoint)
    return result


def _close_episode(twin: RobotTwinClient, result: dict, *, scene: str, source: str, base: str,
                   checkpoint: Optional[str]) -> None:
    """평가 회차를 에피소드로 닫는다 — 실패여도 반드시 닫는다(열린 채면 다음 회가 409 다)."""
    metadata = {'seed': result['seed'], 'scene': scene, 'source': source, 'base': base,
                'placed': result['placed'], 'demonstration_source': DEMONSTRATION_SOURCE,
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


def evaluate(twin: RobotTwinClient, source_name: str, base_name: str, *, seeds: Sequence[int],
             record: bool = False, task_label: str = DEFAULT_TASK_LABEL,
             progress: Optional[TextIO] = None, **kwargs) -> list:
    """`seeds` 마다 한 회씩 평가한다. 한 회가 실패해도 이어 가고, 정책을 못 켜면 멈춘다."""
    out = progress or sys.stdout
    results: list = []
    # 이전 실행이 켜 둔 채 끝났을 수 있다 — 켜진 채면 첫 `return_home` 과 싸운다.
    disable_policy(twin)
    if record:
        twin.outputs('start_session', {'task_label': task_label})
    try:
        for index, seed in enumerate(seeds, start=1):
            print(f'--- 평가 {index}/{len(seeds)}  seed={seed}', file=out, flush=True)
            try:
                result = evaluate_episode(twin, source_name, base_name, seed=seed,
                                          record=record, **kwargs)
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
            print(f'    {_verdict_line(result)}', file=out, flush=True)
            if not result['ok']:
                _recover(twin)
    finally:
        disable_policy(twin)
        if record:
            twin.run('stop_session')
    return results


def _open_gripper(twin: RobotTwinClient) -> Optional[str]:
    """정책을 켜기 전에 그리퍼를 연다. 성공이면 `None`, 아니면 이유를 돌려준다."""
    try:
        result = set_gripper(twin, 'open')
    except (TwinError, OperationFailed) as exc:
        return f'{type(exc).__name__}: {exc}'
    if not result.get('at_goal'):
        return f'at_goal 이 서지 않았다 ({result})'
    return None


def _recover(twin: RobotTwinClient) -> None:
    """다음 회를 위해 손을 비운다 — 쥔 채로 `reset_scene` 을 부르면 쥔 것이 순간이동한다."""
    try:
        set_gripper(twin, 'open')
    except Exception as exc:                                   # noqa: BLE001
        print(f'    그리퍼를 열지 못했다: {exc}')


def _verdict_line(result: dict) -> str:
    if 'check' not in result:
        return f"판정 없음 — {result.get('error', '알 수 없는 이유')}"
    check = result['check']
    verdict = '성공' if result['ok'] else '실패'
    return (f"{verdict} ({result.get('stop')}, {result.get('elapsed_sec', 0.0):.1f} s) — "
            f"가로 어긋남 {check['lateral_m'] * 1000:.1f} mm, 높이차 {check['height_gap_m'] * 1000:.1f} mm, "
            f"그리퍼 {result.get('gripper')}")


def summarize(results: Sequence[dict]) -> dict:
    """성공률 · 끝난 까닭 · 성공까지 걸린 시간."""
    judged = [r for r in results if 'check' in r]
    good = [r for r in judged if r['ok']]
    stops: dict = {}
    for r in results:
        key = r.get('stop') or 'error'
        stops[key] = stops.get(key, 0) + 1
    times = sorted(r['first_success_sec'] for r in good if r.get('first_success_sec') is not None)
    return {'rounds': len(results), 'judged': len(judged), 'success': len(good),
            'success_rate': (len(good) / len(judged)) if judged else None, 'stops': stops,
            'median_time_to_success_sec': times[len(times) // 2] if times else None}


# ----- 명령줄 ---------------------------------------------------------------------

def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Evaluate a learned stacking policy on the twin')
    parser.add_argument('--url', default=DEFAULT_BASE_URL,
                        help='트윈 서버 루트 URL (http(s)://호스트[:포트])')
    parser.add_argument('--twin-id', default='panda01', help='Isaac 트윈의 id')
    parser.add_argument('--source', default='block_a', help='쌓을 물체')
    parser.add_argument('--base', default='cylinder_a', help='받침 물체')
    parser.add_argument('--scene', default=DEFAULT_SCENE)
    parser.add_argument('--seed', type=int, default=None,
                        help='첫 seed — 주면 재현된다(1 씩 늘린다). 생략하면 무작위')
    parser.add_argument('--repeat', type=int, default=10, metavar='N', help='평가 회차 수')
    parser.add_argument('--exclude-seeds', metavar='PATH', nargs='+', action='extend', default=[],
                        help='학습에 쓴 seed 파일 — 여럿을 줄 수 있다(되풀이해도 된다). '
                             'collect --summary-json 출력 또는 한 줄에 하나')
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_SEC,
                        help='회차당 정책 시간 제한(초, 벽시계)')
    parser.add_argument('--stable-sec', type=float, default=DEFAULT_STABLE_SEC,
                        help='성공 조건이 이만큼 이어지면 일찍 끝낸다')
    parser.add_argument('--settle-sec', type=float, default=DEFAULT_SETTLE_SEC,
                        help='정책을 끈 뒤 판정까지 기다리는 시간')
    parser.add_argument('--poll-sec', type=float, default=DEFAULT_POLL_SEC)
    parser.add_argument('--home', default='ready')
    parser.add_argument('--record', action='store_true',
                        help='회차를 에피소드로 남긴다 (rdfp_collect · rosbag 이 떠 있어야 한다 — '
                             '학습용 rosbag_dir 과 분리)')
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
    # 수집을 여러 번 나눠 돌리면 요약 파일도 여럿이다 — 합쳐서 뺀다. 하나라도 못 읽으면 멈춘다
    # (빠뜨린 채 돌면 학습 seed 로 평가할 수 있다).
    for path in args.exclude_seeds:
        try:
            exclude |= load_excluded_seeds(path)
        except (OSError, ValueError) as exc:
            _fatal(f'--exclude-seeds 를 읽지 못했다: {exc}')
            return 2
    twin = RobotTwinClient(base_url=args.url, twin_id=args.twin_id, agent='robot-twin-eval')
    try:
        health = twin.health()
    except urllib.error.URLError as exc:
        _fatal(f'트윈에 연결하지 못했다 ({twin.base}): {exc.reason}')
        return 1
    if health['move_group'] != 'READY':
        _fatal(f"move_group 미준비: {health.get('move_group_error')}")
        return 1
    try:
        require_backend(twin, 'panda_isaac', purpose='쌓기 평가')
    except WrongBackend as exc:
        _fatal(str(exc))
        return 1
    if 'set_policy_active' not in {op.get('name') for op in twin.operations()}:
        _fatal('트윈에 set_policy_active 연산이 없다 — rdfp_ws 를 갱신하고 트윈을 다시 띄운다')
        return 1
    if args.record and health.get('variables', {}).get('session_state') not in ('OK', None):
        _fatal(f"session_state 를 읽을 수 없다 ({health['variables'].get('session_state')}) — "
               '--record 에는 rdfp_collect 가 떠 있어야 한다')
        return 1

    seeds = eval_seeds(args.seed, args.repeat, frozenset(exclude))
    if exclude:
        print(f'학습 seed {len(exclude)} 개를 건너뛴다', file=progress, flush=True)
    try:
        results = evaluate(twin, args.source, args.base, seeds=seeds, record=args.record,
                           task_label=args.task_label, progress=progress, scene=args.scene,
                           home=args.home, checkpoint=args.checkpoint, timeout_sec=args.timeout,
                           stable_sec=args.stable_sec, settle_sec=args.settle_sec,
                           poll_sec=args.poll_sec)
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
    # 작업 실패는 평가 결과다(0). 판정하지 못한 회가 있으면 1 — 성공률이 그만큼 덜 믿을 만하다.
    return 1 if summary['judged'] != summary['rounds'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
