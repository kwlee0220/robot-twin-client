"""peg-in-hole 평가의 판정과 회차 흐름 — 트윈 없이 상태 변수만 흉내 낸다."""

from __future__ import annotations

from typing import Optional

import pytest

from robot_twin_client import evaluate_peg

UPRIGHT = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
HOLE = {'name': 'peg_hole', 'type': 'hole', 'position': {'x': 0.5, 'y': 0.0, 'z': 0.003},
        'entry_point': {'x': 0.5, 'y': 0.0, 'z': 0.028}, 'floor_point': {'x': 0.5, 'y': 0.0, 'z': 0.003},
        'depth': 0.025, 'inner_diameter': 0.017, 'outer_extent_xy': [0.04, 0.04]}
TRAY = {'name': 'peg_tray', 'type': 'tray', 'position': {'x': 0.5, 'y': -0.1, 'z': 0.003},
        'entry_point': {'x': 0.5, 'y': -0.1, 'z': 0.028},
        'floor_point': {'x': 0.5, 'y': -0.1, 'z': 0.003},
        'depth': 0.025, 'inner_diameter': 0.017, 'outer_extent_xy': [0.04, 0.04]}
PLACED = [{'name': 'peg_hole'}, {'name': 'peg_tray'}, {'name': 'peg', 'in': 'peg_tray'}]


class _Twin:
    """상태 변수 넷(scene_objects · fixtures · gripper_state · policy_active)과 연산 기록."""

    def __init__(self, peg_at=(0.5, -0.1, 0.028), goal: str = 'open',
                 policy: Optional[bool] = True) -> None:
        self.peg_at = peg_at
        self.goal = goal
        self.policy = policy
        self.calls: list = []

    def read_raw(self, name: str) -> dict:
        if name == 'scene_objects':
            x, y, z = self.peg_at
            peg = {'type': 'cylinder', 'dimensions': [0.05, 0.008],
                   'pose': {'position': {'x': x, 'y': y, 'z': z}, 'orientation': UPRIGHT}}
            return {'quality': 'OK', 'value': {'objects': {'peg': peg}}}
        if name == 'fixtures':
            return {'quality': 'OK', 'value': {'fixtures': {'peg_hole': HOLE, 'peg_tray': TRAY}}}
        if name == 'gripper_state':
            return {'quality': 'OK', 'value': {'goal': self.goal}}
        if name == 'policy_active':
            if self.policy is None:
                return {'quality': 'NO_DATA'}
            return {'quality': 'OK', 'value': {'data': self.policy}}
        raise KeyError(name)

    def outputs(self, operation: str, inputs: Optional[dict] = None, **_kw) -> dict:
        self.calls.append((operation, inputs))
        if operation == 'set_policy_active' and inputs['active']:
            # 정책이 돌면서 peg 를 구멍에 꽂고 놓았다고 친다.
            self.peg_at, self.goal = (0.5003, 0.0, 0.0281), 'open'
        return {}

    def run(self, operation: str, inputs: Optional[dict] = None) -> dict:
        self.calls.append((operation, inputs))
        return {}


def test_seated_and_released_is_success() -> None:
    twin = _Twin(peg_at=(0.5004, 0.0001, 0.0281), goal='open')
    verdict = evaluate_peg.judge_peg(twin, 'peg_hole')
    assert verdict['success'] and verdict['check']['where'] == 'peg_hole'


@pytest.mark.parametrize('peg_at, goal, why', [
    ((0.5, 0.0, 0.0281), 'grasp', '쥔 채로는 성공이 아니다 — 놓기까지가 작업이다'),
    ((0.5, 0.0, 0.040), 'open', '입구 위에 떠 있다'),
    ((0.5, -0.1, 0.028), 'open', '출발 고정물(트레이)에 그대로 있다'),
    ((0.5035, 0.0, 0.028), 'open', '입구 옆으로 어긋났다'),
])
def test_not_seated_or_not_released_is_failure(peg_at, goal, why) -> None:
    twin = _Twin(peg_at=peg_at, goal=goal)
    assert not evaluate_peg.judge_peg(twin, 'peg_hole')['success'], why


def test_episode_resets_enables_watches_and_always_disables(monkeypatch) -> None:
    twin = _Twin()
    monkeypatch.setattr(evaluate_peg, 'reset_scene', lambda _t, scene, seed: PLACED)
    monkeypatch.setattr(evaluate_peg, '_open_gripper', lambda _t: None)
    clock = {'t': 0.0}

    def sleep(sec: float) -> None:
        clock['t'] += sec

    result = evaluate_peg.evaluate_peg_episode(twin, seed=7, record=True, stable_sec=1.0,
                                               poll_sec=0.5, settle_sec=0.0,
                                               clock=lambda: clock['t'], sleep=sleep)

    assert result['ok'] and result['stop'] == 'success'
    assert (result['source'], result['destination']) == ('peg_tray', 'peg_hole')
    ops = [c[0] for c in twin.calls]
    assert ops[0] == 'start_episode' and ops[-1] == 'stop_episode'
    assert ('set_policy_active', {'active': False}) in twin.calls, '정책은 반드시 끈다'
    meta = twin.calls[-1][1]['metadata']
    assert meta['demonstration_source'] == 'policy', '평가가 시연으로 섞이면 안 된다'
    assert twin.calls[-1][1]['outcome'] == 'success'


def test_timeout_is_a_judged_failure(monkeypatch) -> None:
    twin = _Twin()
    twin.outputs = lambda op, inputs=None, **kw: twin.calls.append((op, inputs)) or {}
    monkeypatch.setattr(evaluate_peg, 'reset_scene', lambda _t, scene, seed: PLACED)
    monkeypatch.setattr(evaluate_peg, '_open_gripper', lambda _t: None)
    clock = {'t': 0.0}

    def sleep(sec: float) -> None:
        clock['t'] += sec

    result = evaluate_peg.evaluate_peg_episode(twin, seed=1, timeout_sec=3.0, poll_sec=0.5,
                                               settle_sec=0.0, clock=lambda: clock['t'],
                                               sleep=sleep)
    assert not result['ok'] and result['stop'] == 'timeout'
    assert result['check']['where'] == 'peg_tray'
    assert ('set_policy_active', {'active': False}) in twin.calls
