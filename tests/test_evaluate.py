"""정책 평가 루프 — 켜고 끄는 순서 · 끝내는 조건 · 판정 · seed 분리."""

from __future__ import annotations

from typing import Callable, Optional

import json

import pytest

from robot_twin_client import evaluate
from robot_twin_client.client import OperationFailed

PLACED = [{'name': 'block_a', 'position': {'x': 0.4, 'y': 0.0, 'z': 0.02}},
          {'name': 'cylinder_a', 'position': {'x': 0.5, 'y': 0.1, 'z': 0.04}}]
STACKED = {'stacked': True, 'lateral_m': 0.003, 'height_gap_m': 0.06, 'expected_gap_m': 0.06}
LOOSE = {'stacked': False, 'lateral_m': 0.12, 'height_gap_m': -0.02, 'expected_gap_m': 0.06}


class Clock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class EvalTwin:
    """평가에 쓰는 연산 · 변수만 흉내 낸다. 정책이 켜진 뒤의 세계는 `world(t)` 가 정한다."""

    def __init__(self, clock: Clock, *, world: Optional[Callable[[float], tuple]] = None,
                 refuse_enable: int = 0, refuse_reason: str = 'camera rate not measured yet',
                 node_turns_off_at: Optional[float] = None) -> None:
        self.clock = clock
        self.calls: list = []
        self.active = False
        self.enabled_at: Optional[float] = None
        # (얹혔나, 그리퍼 심볼) — 켠 뒤 경과 시간의 함수
        self.world = world or (lambda t: (False, 'open'))
        self.refuse_enable = refuse_enable
        self.refuse_reason = refuse_reason
        self.node_turns_off_at = node_turns_off_at

    def _elapsed(self) -> float:
        return 0.0 if self.enabled_at is None else self.clock.now - self.enabled_at

    def run(self, operation: str, inputs: Optional[dict] = None) -> dict:
        inputs = inputs or {}
        self.calls.append((operation, inputs))
        if operation == 'set_policy_active':
            if inputs['active'] and self.refuse_enable > 0:
                self.refuse_enable -= 1
                return {'status': 'FAILED', 'error': {'code': 'PRECONDITION_FAILED',
                                                      'message': self.refuse_reason}}
            self.active = inputs['active']
            if self.active:
                self.enabled_at = self.clock.now
            return {'status': 'COMPLETED', 'outputs': {'active': self.active, 'message': ''}}
        if operation == 'move_gripper_to_target':
            return {'status': 'COMPLETED', 'outputs': {'at_goal': True}}
        return {'status': 'COMPLETED', 'outputs': {}}

    def outputs(self, operation: str, inputs: Optional[dict] = None, **kwargs) -> dict:
        state = self.run(operation, inputs)
        if state['status'] != 'COMPLETED':
            raise OperationFailed(operation, state)
        return state['outputs']

    def read_raw(self, name: str) -> dict:
        if name == 'policy_active':
            if (self.active and self.node_turns_off_at is not None
                    and self._elapsed() >= self.node_turns_off_at):
                self.active = False
            return {'quality': 'OK', 'value': {'data': self.active}}
        if name == 'gripper_state':
            return {'quality': 'OK', 'value': {'goal': self.world(self._elapsed())[1]}}
        raise AssertionError(name)

    def stacked_now(self) -> dict:
        return STACKED if self.world(self._elapsed())[0] else LOOSE

    def ops(self) -> list:
        return [c[0] for c in self.calls]


@pytest.fixture
def clock() -> Clock:
    return Clock()


@pytest.fixture(autouse=True)
def _stubs(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(evaluate, 'reset_scene', lambda twin, scene, seed: PLACED)
    monkeypatch.setattr(evaluate, 'return_home', lambda twin, home: True)
    monkeypatch.setattr(evaluate, 'verify_stacked', lambda twin, s, b: twin.stacked_now())


def _episode(twin: EvalTwin, clock: Clock, **kw) -> dict:
    kw.setdefault('timeout_sec', 20.0)
    return evaluate.evaluate_episode(twin, 'block_a', 'cylinder_a', seed=7, clock=clock,
                                     sleep=clock.sleep, **kw)


# ----- 한 회 ---------------------------------------------------------------------

def test_success_stops_early_once_stacked_and_released(clock: Clock) -> None:
    # 4 s 에 쥔 채 얹고, 5 s 에 놓는다 — 놓은 뒤 1.5 s 이어져야 끝난다
    twin = EvalTwin(clock, world=lambda t: (t >= 4.0, 'open' if t >= 5.0 or t < 2.0 else 'grasp'))
    result = _episode(twin, clock)
    assert result['ok'] is True
    assert result['stop'] == 'success'
    assert result['first_success_sec'] == pytest.approx(5.0)
    assert 6.5 <= result['elapsed_sec'] < 7.5
    # 켜고 → 끄고. 판정은 끈 뒤다
    assert [c for c in twin.ops() if c == 'set_policy_active'] == ['set_policy_active'] * 2
    assert twin.active is False


def test_stacked_but_still_grasping_is_not_success(clock: Clock) -> None:
    twin = EvalTwin(clock, world=lambda t: (t >= 1.0, 'grasp'))
    result = _episode(twin, clock, timeout_sec=5.0)
    assert result['stop'] == 'timeout'
    assert result['ok'] is False
    assert result['gripper'] == 'grasp'


def test_brief_success_must_last_stable_sec(clock: Clock) -> None:
    # 1 s 동안만 얹혀 있다 굴러떨어진다 — 일찍 끝내지 않는다
    twin = EvalTwin(clock, world=lambda t: (3.0 <= t < 4.0, 'open'))
    result = _episode(twin, clock, timeout_sec=8.0)
    assert result['stop'] == 'timeout'
    assert result['ok'] is False
    assert result['first_success_sec'] == pytest.approx(3.0)


def test_node_turning_itself_off_ends_the_round(clock: Clock) -> None:
    twin = EvalTwin(clock, node_turns_off_at=3.0)
    result = _episode(twin, clock)
    assert result['stop'] == 'policy_inactive'
    assert result['elapsed_sec'] == pytest.approx(3.0)


def test_refused_enable_is_retried_while_the_node_measures(clock: Clock) -> None:
    twin = EvalTwin(clock, refuse_enable=3, world=lambda t: (True, 'open'))
    result = _episode(twin, clock)
    assert result['ok'] is True
    assert twin.ops().count('set_policy_active') == 3 + 1 + 1


def test_persistent_refusal_stops_with_the_reason_and_disables(clock: Clock) -> None:
    twin = EvalTwin(clock, refuse_enable=10 ** 6, refuse_reason='spec mismatch: chunk_len')
    with pytest.raises(evaluate.PolicyUnavailable, match='chunk_len'):
        _episode(twin, clock, enable_retry_sec=5.0)
    assert twin.calls[-1] == ('set_policy_active', {'active': False})


def test_recorded_round_is_closed_with_policy_source(clock: Clock) -> None:
    twin = EvalTwin(clock, world=lambda t: (True, 'open'))
    _episode(twin, clock, record=True, checkpoint='act_v1')
    names = twin.ops()
    # 배치 · 복귀 뒤에 열고, 정책을 켠다
    assert names.index('start_episode') < names.index('set_policy_active')
    stop = [inputs for op, inputs in twin.calls if op == 'stop_episode'][0]
    assert stop['outcome'] == 'success'
    # 트윈 기본값(twin)이면 export 가 시연으로 센다
    assert stop['metadata']['demonstration_source'] == 'policy'
    assert stop['metadata']['eval']['checkpoint'] == 'act_v1'
    assert stop['metadata']['seed'] == 7


def test_recorded_round_is_closed_even_when_enable_fails(clock: Clock) -> None:
    twin = EvalTwin(clock, refuse_enable=10 ** 6)
    with pytest.raises(evaluate.PolicyUnavailable):
        _episode(twin, clock, record=True, enable_retry_sec=1.0)
    stop = [inputs for op, inputs in twin.calls if op == 'stop_episode']
    assert stop and stop[0]['outcome'] == 'failure'


def test_failed_home_does_not_enable_the_policy(clock: Clock, monkeypatch) -> None:
    monkeypatch.setattr(evaluate, 'return_home', lambda twin, home: False)
    twin = EvalTwin(clock)
    result = _episode(twin, clock)
    assert result['ok'] is False and 'set_policy_active' not in twin.ops()


def test_gripper_is_opened_before_the_policy_and_the_recording(clock: Clock) -> None:
    """닫힌 그리퍼로 켜면 정책이 첫 프레임부터 grasp 를 낸다 — 켜기 · 녹화보다 먼저 연다."""
    twin = EvalTwin(clock)
    _episode(twin, clock, record=True)
    ops = twin.ops()
    opened = twin.calls.index(('move_gripper_to_target', {'target': 'open'}))
    assert opened < ops.index('start_episode') < ops.index('set_policy_active')


class _GripperStuckTwin(EvalTwin):
    def run(self, operation: str, inputs: Optional[dict] = None) -> dict:
        if operation == 'move_gripper_to_target':
            self.calls.append((operation, inputs or {}))
            return {'status': 'COMPLETED', 'outputs': {'at_goal': False, 'width': 0.0}}
        return super().run(operation, inputs)


class _GripperFailsTwin(EvalTwin):
    def run(self, operation: str, inputs: Optional[dict] = None) -> dict:
        if operation == 'move_gripper_to_target':
            self.calls.append((operation, inputs or {}))
            return {'status': 'FAILED', 'error': {'code': 'TIMEOUT', 'message': 'gripper'}}
        return super().run(operation, inputs)


@pytest.mark.parametrize('twin_type', [_GripperStuckTwin, _GripperFailsTwin])
def test_gripper_that_does_not_open_keeps_the_policy_off(clock: Clock, twin_type) -> None:
    twin = twin_type(clock)
    result = _episode(twin, clock, record=True)
    assert result['ok'] is False and '그리퍼를 열지 못했다' in result['error']
    assert 'set_policy_active' not in twin.ops() and 'start_episode' not in twin.ops()


# ----- 여러 회 -------------------------------------------------------------------

def test_loop_continues_after_failures_and_stops_on_unavailable_policy(clock: Clock,
                                                                       monkeypatch) -> None:
    calls = []

    def fake_episode(twin, source, base, *, seed, record, **kw):
        calls.append(seed)
        if seed == 3:
            raise evaluate.PolicyUnavailable('node gone')
        return {'ok': seed == 1, 'seed': seed, 'check': STACKED, 'stop': 'timeout',
                'elapsed_sec': 1.0, 'gripper': 'open'}

    monkeypatch.setattr(evaluate, 'evaluate_episode', fake_episode)
    twin = EvalTwin(clock)
    results = evaluate.evaluate(twin, 'block_a', 'cylinder_a', seeds=[1, 2, 3, 4], record=True)
    assert calls == [1, 2, 3]
    assert [r['seed'] for r in results] == [1, 2, 3]
    assert 'node gone' in results[-1]['error']
    # 시작 전에 정책을 끄고, 끝에 세션을 닫는다
    assert twin.calls[0] == ('set_policy_active', {'active': False})
    assert twin.ops()[-1] == 'stop_session'


def test_summary_counts_only_judged_rounds() -> None:
    results = [{'ok': True, 'check': STACKED, 'stop': 'success', 'first_success_sec': 12.0},
               {'ok': True, 'check': STACKED, 'stop': 'success', 'first_success_sec': 8.0},
               {'ok': False, 'check': LOOSE, 'stop': 'timeout'},
               {'ok': False, 'error': 'reset failed'}]
    s = evaluate.summarize(results)
    assert (s['rounds'], s['judged'], s['success']) == (4, 3, 2)
    assert s['success_rate'] == pytest.approx(2 / 3)
    assert s['stops'] == {'success': 2, 'timeout': 1, 'error': 1}
    assert s['median_time_to_success_sec'] == 12.0


# ----- seed ----------------------------------------------------------------------

def test_eval_seeds_skip_training_seeds() -> None:
    assert evaluate.eval_seeds(100, 4, frozenset({101, 103})) == [100, 102, 104, 105]
    random_seeds = evaluate.eval_seeds(None, 5, frozenset({1, 2}))
    assert len(set(random_seeds)) == 5 and not ({1, 2} & set(random_seeds))


def test_load_excluded_seeds_reads_collect_summary_and_plain_lists(tmp_path) -> None:
    summary = tmp_path / 'collect.json'
    summary.write_text(json.dumps([{'seed': 5, 'ok': True}, {'seed': 9, 'ok': False}]))
    assert evaluate.load_excluded_seeds(str(summary)) == {5, 9}
    plain = tmp_path / 'seeds.txt'
    plain.write_text('# 수집 seed\n11\n\n12  # 두 번째\n')
    assert evaluate.load_excluded_seeds(str(plain)) == {11, 12}
    ints = tmp_path / 'ints.json'
    ints.write_text('[1, 2, 3]')
    assert evaluate.load_excluded_seeds(str(ints)) == {1, 2, 3}
    single = tmp_path / 'one.txt'
    single.write_text('42\n')                       # 한 줄짜리 텍스트는 JSON 정수로도 읽힌다
    assert evaluate.load_excluded_seeds(str(single)) == {42}


def _ready_twin(clock):
    twin = EvalTwin(clock)
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    twin.meta = lambda: {'backend': 'panda_isaac'}
    twin.operations = lambda: [{'name': 'reset_scene'}, {'name': 'set_policy_active'}]
    return twin


def test_exclude_seeds_from_several_files_are_merged(monkeypatch, tmp_path, clock) -> None:
    """수집을 나눠 돌렸으면 요약 파일이 여럿이다 — 모두 합쳐 뺀다(nargs 와 되풀이 둘 다)."""
    first, second, third = tmp_path / 'a.json', tmp_path / 'b.json', tmp_path / 'c.txt'
    first.write_text(json.dumps([{'seed': 100}, {'seed': 101}]))
    second.write_text(json.dumps([{'seed': 102}]))
    third.write_text('104\n')
    seen = {}

    def fake_evaluate(_twin, _source, _base, *, seeds, **_kwargs):
        seen['seeds'] = seeds
        return []
    monkeypatch.setattr(evaluate, 'RobotTwinClient', lambda **kwargs: _ready_twin(clock))
    monkeypatch.setattr(evaluate, 'evaluate', fake_evaluate)
    evaluate.main(['--repeat', '3', '--seed', '100',
                   '--exclude-seeds', str(first), str(second), '--exclude-seeds', str(third)])
    assert seen['seeds'] == [103, 105, 106]


def test_an_unreadable_exclude_file_stops_before_the_twin(monkeypatch, tmp_path, clock) -> None:
    """하나라도 못 읽으면 멈춘다 — 빠뜨린 채 돌면 학습 seed 로 평가할 수 있다."""
    good = tmp_path / 'a.json'
    good.write_text('[1]')
    monkeypatch.setattr(evaluate, 'RobotTwinClient', lambda **kwargs: pytest.fail('connected'))
    assert evaluate.main(['--exclude-seeds', str(good), str(tmp_path / 'missing.json')]) == 2


def test_main_refuses_a_twin_without_the_policy_switch(monkeypatch, capsys, clock) -> None:
    twin = EvalTwin(clock)
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    twin.meta = lambda: {'backend': 'panda_isaac'}
    twin.operations = lambda: [{'name': 'reset_scene'}]
    monkeypatch.setattr(evaluate, 'RobotTwinClient', lambda **kwargs: twin)
    assert evaluate.main(['--repeat', '1']) == 1
    assert 'set_policy_active' in capsys.readouterr().err
    assert twin.calls == []
