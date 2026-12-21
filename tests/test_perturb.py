"""바로잡기 시연 — 섭동 계획 · 하강 경로 삽입 · 가릴 연산 기록.

**여기서 지키는 성질은 셋이다.**

1. 섭동은 seed 에서 결정적으로 나오고, 배치 난수와 섞이지 않는다.
2. P · C 는 안전 범위(손끝 높이 하한 · 이웃 물체) 안에 있고, C 는 바른 xy · yaw 로 돌아간다.
3. **P 의 `operation_id` 를 못 얻으면 그 에피소드는 실패로 닫히고 기록이 미완으로 남는다** —
   가릴 연산을 지목하지 못한 섭동 동작이 학습되면 정책이 "빗나간 곳으로 가라"를 배운다.
"""

from __future__ import annotations

from typing import Optional

import importlib
import math

import pytest

from robot_twin_client import pick_n_place
from robot_twin_client.geometry import down_with_yaw, yaw_of
from robot_twin_client.panda_hand import tcp_from_arm_pose
from robot_twin_client.perturb import (PERTURBATION_VERSION, EpisodePerturbation, Obstacle,
                                       PerturbConfig, footprint_radius)
from robot_twin_client.stack import stack_failure

from test_stack import HELD, OPENED, SceneTwin

collect = importlib.import_module('robot_twin_client.collect')

FINAL = {'position': {'x': 0.45, 'y': 0.05, 'z': 0.325}, 'orientation': down_with_yaw(0.3)}
ALWAYS = PerturbConfig(prob=1.0)


@pytest.fixture(autouse=True)
def _no_settle(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(pick_n_place, 'SETTLE_SEC', 0.0)


# ----- 계획 -----------------------------------------------------------------

def test_same_seed_gives_the_same_perturbation() -> None:
    a = EpisodePerturbation.for_episode(ALWAYS, 42).plan('pick', final=FINAL, z_above=0.55,
                                                         floor_z=0.37)
    b = EpisodePerturbation.for_episode(ALWAYS, 42).plan('pick', final=FINAL, z_above=0.55,
                                                         floor_z=0.37)
    c = EpisodePerturbation.for_episode(ALWAYS, 43).plan('pick', final=FINAL, z_above=0.55,
                                                         floor_z=0.37)
    assert a == b
    assert a != c


def test_place_draw_does_not_depend_on_the_pick_geometry() -> None:
    """놓을 높이는 물린 위치를 잰 뒤에 정해진다 — 그래도 같은 seed 면 같은 놓기 섭동이 나와야 한다."""
    one = EpisodePerturbation.for_episode(ALWAYS, 7)
    one.plan('pick', final=FINAL, z_above=0.55, floor_z=0.37)
    two = EpisodePerturbation.for_episode(ALWAYS, 7)
    assert (one.plan('place', final=FINAL, z_above=0.6, floor_z=0.40)
            == two.plan('place', final=FINAL, z_above=0.6, floor_z=0.40))


@pytest.mark.parametrize('seed', range(40))
def test_plan_stays_within_the_designed_ranges(seed: int) -> None:
    cfg = ALWAYS
    plan = EpisodePerturbation.for_episode(cfg, seed).plan('pick', final=FINAL, z_above=0.55,
                                                           floor_z=0.37)
    dx, dy = plan.offset_m
    assert cfg.min_offset_m - 1e-12 <= math.hypot(dx, dy) <= cfg.max_offset_m + 1e-12
    assert 0.37 <= plan.z_c <= plan.z_p <= 0.55
    assert plan.z_p - plan.z_c == pytest.approx(min(cfg.correction_descent_m, plan.z_p - 0.37))
    assert abs(plan.yaw_deg) <= cfg.max_yaw_deg
    # P 는 비틀고, C 는 바른 xy · yaw 로 돌아간다.
    assert plan.p_pose['position']['x'] == pytest.approx(0.45 + dx)
    assert math.degrees(yaw_of(plan.p_pose['orientation']) - 0.3) == pytest.approx(plan.yaw_deg)
    assert plan.c_pose['position']['x'] == 0.45 and plan.c_pose['position']['y'] == 0.05
    assert plan.c_pose['orientation'] == FINAL['orientation']


def test_probability_zero_never_perturbs_but_still_records() -> None:
    """섭동하지 않게 뽑힌 에피소드도 metadata 를 남긴다 — 옛 에피소드와 가르기 위해서다."""
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=0.0), 1)
    assert perturbation.plan('pick', final=FINAL, z_above=0.55, floor_z=0.37) is None
    meta = perturbation.metadata()
    assert meta['version'] == PERTURBATION_VERSION
    assert meta['masked_operations'] == [] and meta['complete'] is True
    assert meta['pick'] is None and meta['place'] is None


def test_p_keeps_away_from_a_neighbor() -> None:
    """이웃 물체 바로 옆을 겨냥하면, 이웃에서 먼 방향만 고른다."""
    neighbor = Obstacle(0.45 + 0.03, 0.05, 0.03)
    for seed in range(30):
        plan = EpisodePerturbation.for_episode(ALWAYS, seed).plan(
            'pick', final=FINAL, z_above=0.55, floor_z=0.37, obstacles=[neighbor])
        if plan is None:
            continue
        x, y = plan.p_pose['position']['x'], plan.p_pose['position']['y']
        assert math.hypot(x - neighbor.x, y - neighbor.y) >= neighbor.radius + 0.03


def test_a_stage_boxed_in_by_neighbors_is_left_clean() -> None:
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 3)
    plan = perturbation.plan('pick', final=FINAL, z_above=0.55, floor_z=0.37,
                             obstacles=[Obstacle(0.45, 0.05, 0.1)])
    assert plan is None
    assert 'neighbor' in perturbation.note


def test_footprint_follows_the_solid_primitive_order() -> None:
    assert footprint_radius({'type': 'box', 'dimensions': [0.05, 0.05, 0.05]}) == pytest.approx(
        math.hypot(0.05, 0.05) / 2)
    assert footprint_radius({'type': 'cylinder', 'dimensions': [0.06, 0.03]}) == 0.03


@pytest.mark.parametrize('bad', [dict(prob=1.5), dict(min_offset_m=0.04, max_offset_m=0.03),
                                 dict(max_tries=0)])
def test_bad_config_is_rejected(bad: dict) -> None:
    with pytest.raises(ValueError):
        PerturbConfig(**bad)


# ----- 하강 경로 삽입 -------------------------------------------------------

class _OpTwin(SceneTwin):
    """이동마다 `operation_id` 를 붙여 돌려준다. `missing` 번째 이동은 식별자를 빼고, `stuck` 번째는 미도달."""

    def __init__(self, *, missing: Optional[int] = None, stuck: Optional[int] = None,
                 **kwargs) -> None:
        super().__init__(gripper_by_target={'open': OPENED, 'grasp': HELD}, **kwargs)
        self._n = 0
        self._missing = missing
        self._stuck = stuck
        self.moves: list = []

    def run(self, operation: str, inputs: Optional[dict] = None) -> dict:
        state = super().run(operation, inputs)
        if operation == 'move_linear':
            self._n += 1
            target = tcp_from_arm_pose(inputs['pose'])['position']
            self.moves.append((f'op{self._n}', target))
            outputs = dict(state['outputs'])
            if self._n != self._missing:
                outputs['operation_id'] = f'op{self._n}'
            if self._n == self._stuck:
                outputs['final_pose'] = {'pose': {'position': {'x': 9.0, 'y': 9.0, 'z': 9.0}}}
            state = {**state, 'outputs': outputs}
        return state


def test_stack_inserts_d_p_and_c_and_masks_only_p() -> None:
    """above → D → P → C → grasp → 상승 → 놓을 자리 above → D → P → C → target → 상승.

    가리는 것은 P 둘뿐이다 — D 는 바른 하강이라 레이블에 남는다.
    """
    twin = _OpTwin()
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 11)

    assert stack_failure(twin, 'block_a', 'cylinder_a', home=None, perturbation=perturbation) is None

    assert len(twin.moves) == 12
    assert perturbation.masked_operations == ['op3', 'op9']
    meta = perturbation.metadata()
    assert meta['complete'] is True and meta['pick']['descent'] and meta['place']['descent']
    above, d, p, c, grasp = (twin.moves[i][1] for i in range(5))
    # D 는 접근 지점에서 수직으로 내려간다.
    assert d['x'] == pytest.approx(above['x']) and d['y'] == pytest.approx(above['y'])
    assert d['z'] < above['z']
    # P 는 그 높이에서 수평으로만 비킨다.
    assert p['z'] == pytest.approx(d['z'])
    assert math.hypot(p['x'] - d['x'], p['y'] - d['y']) >= ALWAYS.min_offset_m - 1e-9
    # C 는 바른 xy 로 돌아가고, 이어지는 하강은 그 xy 에서 수직이다.
    assert c['x'] == pytest.approx(grasp['x']) and c['y'] == pytest.approx(grasp['y'])
    assert c['z'] > grasp['z']


def test_d_is_skipped_when_p_sits_at_the_approach_height() -> None:
    """z_p 가 이송 높이에 붙으면 내려갈 거리가 없다 — D 없이 P 가 바로 간다."""
    cfg = PerturbConfig(prob=1.0, min_descent_m=1.0)
    plan = EpisodePerturbation.for_episode(cfg, 11).plan('pick', final=FINAL, z_above=0.55,
                                                         floor_z=0.37)
    assert plan.d_pose is None and plan.record()['descent'] is False

    twin = _OpTwin()
    perturbation = EpisodePerturbation.for_episode(cfg, 11)
    assert stack_failure(twin, 'block_a', 'cylinder_a', home=None, perturbation=perturbation) is None
    assert len(twin.moves) == 10
    assert perturbation.masked_operations == ['op2', 'op7']


def test_d_keeps_the_final_xy_and_yaw() -> None:
    plan = EpisodePerturbation.for_episode(ALWAYS, 4).plan('pick', final=FINAL, z_above=0.55,
                                                           floor_z=0.37)
    assert plan.d_pose['position'] == {'x': 0.45, 'y': 0.05, 'z': plan.z_p}
    assert plan.d_pose['orientation'] == FINAL['orientation']


def test_unreached_descent_fails_but_the_record_stays_complete() -> None:
    """D 에서 멈추면 가릴 연산을 아직 안 보냈다 — 실패지만 기록은 완결이다."""
    twin = _OpTwin(stuck=2)
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 11)

    failure = stack_failure(twin, 'block_a', 'cylinder_a', home=None, perturbation=perturbation)

    assert '섭동 전 하강 실패' in failure
    assert perturbation.masked_operations == []
    assert perturbation.metadata()['complete'] is True


def test_missing_operation_id_fails_the_episode_and_marks_it_incomplete() -> None:
    twin = _OpTwin(missing=3)
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 11)

    failure = stack_failure(twin, 'block_a', 'cylinder_a', home=None, perturbation=perturbation)

    assert failure.startswith('집기: ') and 'operation_id' in failure
    assert perturbation.metadata()['complete'] is False
    assert len(twin.moves) == 3                     # C 도 최종 하강도 하지 않았다


def test_unreached_correction_marks_the_record_incomplete() -> None:
    twin = _OpTwin(stuck=4)
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 11)

    failure = stack_failure(twin, 'block_a', 'cylinder_a', home=None, perturbation=perturbation)

    assert '바로잡기 이동 실패' in failure
    assert perturbation.masked_operations == ['op3']
    assert perturbation.metadata()['complete'] is False


@pytest.mark.parametrize('fail_at, complete', [(1, True), (2, False), (3, False)])
def test_exception_inside_the_detour(monkeypatch, fail_at: int, complete: bool) -> None:
    """D 중 예외는 가릴 연산을 보내기 전이라 완결, P · C 중 예외는 미완이다."""
    perturbation = EpisodePerturbation.for_episode(ALWAYS, 11)
    plan = perturbation.plan('pick', final=FINAL, z_above=0.55, floor_z=0.37)
    assert plan.d_pose is not None
    real = pick_n_place.move_linear_verified
    calls = []

    def flaky(*args, **kwargs):
        calls.append(1)
        if len(calls) == fail_at:
            raise TimeoutError('twin went away')
        return real(*args, **kwargs)

    monkeypatch.setattr(pick_n_place, 'move_linear_verified', flaky)
    with pytest.raises(TimeoutError):
        pick_n_place.detour_failure(_OpTwin(), plan, perturbation)
    assert perturbation.metadata()['complete'] is complete


def test_without_perturbation_the_sequence_is_unchanged() -> None:
    twin = _OpTwin()
    assert stack_failure(twin, 'block_a', 'cylinder_a', home=None) is None
    assert len(twin.moves) == 6


# ----- 수집 metadata ------------------------------------------------------

def _collect_one(monkeypatch, twin, **kwargs) -> dict:
    monkeypatch.setattr(collect, 'reset_scene', lambda twin, scene, seed: [
        {'name': 'block_a'}, {'name': 'cylinder_a'}])
    monkeypatch.setattr(collect, 'return_home', lambda twin, home: True)
    monkeypatch.setattr(collect, 'verify_stacked', lambda twin, s, b: {
        'stacked': True, 'lateral_m': 0.001, 'height_gap_m': 0.055})
    collect.collect_episode(twin, 'block_a', 'cylinder_a', seed=5, home=None, **kwargs)
    return [inputs for name, inputs in twin.calls if name == 'stop_episode'][0]['metadata']


def test_collected_metadata_carries_the_perturbation(monkeypatch) -> None:
    meta = _collect_one(monkeypatch, _OpTwin(), perturb=ALWAYS)
    assert meta['perturbation']['masked_operations'] == ['op3', 'op9']
    assert meta['perturbation']['perturb_seed'] == 6


def test_collection_without_perturb_has_no_perturbation_key(monkeypatch) -> None:
    """키가 없는 것이 '섭동 기능 이전과 같다'의 표시다 — 기존 수집은 바뀌지 않는다."""
    assert 'perturbation' not in _collect_one(monkeypatch, _OpTwin())


def test_cli_turns_perturbation_on_only_when_asked() -> None:
    assert collect._parse_args([]).perturb_prob is None
    args = collect._parse_args(['--perturb-prob', '1', '--perturb-max-mm', '30'])
    assert args.perturb_prob == 1.0 and args.perturb_max_mm == 30.0


def test_accept_skips_directions_without_changing_the_drawn_height() -> None:
    """호출자 조건(`accept`)은 방향 후보만 거른다 — 같은 seed 의 높이 · 크기는 그대로다."""
    config = PerturbConfig(prob=1.0)
    free = EpisodePerturbation.for_episode(config, 5).plan(
        'pick', final=FINAL, z_above=0.55, floor_z=0.37)
    seen = []

    def accept(dx: float, dy: float, z_p: float) -> bool:
        seen.append(z_p)
        return dy > 0.0
    bound = EpisodePerturbation.for_episode(config, 5).plan(
        'pick', final=FINAL, z_above=0.55, floor_z=0.37, accept=accept)

    assert bound is not None and bound.offset_m[1] > 0.0
    assert bound.z_p == free.z_p and set(seen) == {free.z_p}
    assert math.hypot(*bound.offset_m) == pytest.approx(math.hypot(*free.offset_m))


def test_when_no_direction_is_accepted_the_stage_is_left_clean() -> None:
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), 5)

    plan = perturbation.plan('pick', final=FINAL, z_above=0.55, floor_z=0.37,
                             accept=lambda dx, dy, z: False)

    assert plan is None and 'pick' in perturbation.note


# ---------------------------------------------------------------- 어긋난 쥐기


def test_grasp_offset_does_not_change_the_pick_and_place_draws() -> None:
    """어긋난 쥐기를 켜도 같은 seed 의 바로잡기 섭동은 그대로다 — 난수를 뒤에 뽑는다."""
    for seed in range(50):
        off = EpisodePerturbation.for_episode(PerturbConfig(prob=0.5), seed)
        on = EpisodePerturbation.for_episode(PerturbConfig(prob=0.5, grasp_offset_prob=1.0), seed)
        assert off.draws['pick'] == on.draws['pick']
        assert off.draws['place'] == on.draws['place']


def test_grasp_offset_stays_within_its_ranges() -> None:
    plans = [EpisodePerturbation.for_episode(PerturbConfig(prob=0.0, grasp_offset_prob=1.0),
                                             seed).grasp_offset() for seed in range(300)]
    assert all(p is not None for p in plans)
    for plan in plans:
        assert 0.002 - 1e-9 <= math.hypot(*plan.offset_m) <= 0.007 + 1e-9
        assert 0.0 <= plan.low_m <= 0.005
    # 방향은 고르게 퍼진다 — 네 사분면 모두 나온다.
    assert {(p.offset_m[0] > 0, p.offset_m[1] > 0) for p in plans} == {
        (True, True), (True, False), (False, True), (False, False)}


def test_grasp_offset_is_recorded_only_when_enabled() -> None:
    off = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), 3)
    assert off.grasp_offset() is None
    assert 'grasp' not in off.metadata()

    on = EpisodePerturbation.for_episode(PerturbConfig(prob=0.0, grasp_offset_prob=1.0), 3)
    plan = on.grasp_offset()
    body = on.metadata()
    assert body['grasp'] == plan.record()
    assert body['grasp_offset_prob'] == 1.0


@pytest.mark.parametrize('bad', [{'grasp_offset_prob': 1.5}, {'grasp_offset_min_m': 0.01},
                                 {'grasp_offset_max_low_m': -0.001}])
def test_bad_grasp_offset_config_is_rejected(bad: dict) -> None:
    with pytest.raises(ValueError):
        PerturbConfig(**bad)
