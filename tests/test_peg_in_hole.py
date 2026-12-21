"""`peg_in_hole` 의 **판정 셋** — 기하 확인 · 앉음 확인 · 파지 오프셋.

셋 다 *"집어서 옮긴다"* 만으로는 나오지 않고, 틀렸을 때 증상이 **에러가 아니라
물체가 씬 밖으로 날아가는 것**이라 여기서 고정한다. 로봇은 쓰지 않는다 — 트윈 REST 를
흉내내는 가짜로 값만 먹인다.
"""

from __future__ import annotations

from typing import Any, Optional
from datetime import datetime, timezone

import math

import pytest

from robot_twin_client import peg_in_hole
from robot_twin_client.peg_in_hole import (
    FINGERTIP_OFFSET, GRASP_YAW, PegInHoleError, check_geometry, covers_xy,
    down_with_yaw, floor_at, grasp_height, other_fixture, tilt_deg, top_z,
    vertical_half_extent)
from robot_twin_client.perturb import EpisodePerturbation, PerturbConfig


def test_contact_descent_still_stops_when_settling_cannot_be_confirmed(monkeypatch):
    from robot_twin_client import peg_in_hole
    monkeypatch.setattr(peg_in_hole, 'move_linear_verified', lambda *a, **kw: {
        'reached': False, 'reason': 'SETTLE_TIMEOUT', 'why': 'not settled',
        'result': {'status': 'COMPLETED'}})
    with pytest.raises(PegInHoleError) as caught:
        peg_in_hole._go(object(), .5, 0, .03, velocity_scaling=.1, require_reached=False)
    assert caught.value.holding is True
    assert 'not settled' in str(caught.value)


# 실측값 (2026-09-09, 빌드 MMR-Build_260907)
HOLE = {'name': 'peg_hole', 'type': 'hole',
        'position': {'x': 0.5, 'y': 0.0, 'z': 0.003},
        'entry_point': {'x': 0.5, 'y': 0.0, 'z': 0.028},
        'floor_point': {'x': 0.5, 'y': 0.0, 'z': 0.003},
        'depth': 0.025, 'inner_diameter': 0.017,
        'outer_extent_xy': [0.04, 0.04]}
# 안쪽은 2026-09-11 에 메시에서 쟀다 — 보어가 구멍과 같다 (r 8.500, 바닥 z=0).
# **입구 모따기만 다르다**: 구멍은 반경 9.473 mm 로 벌어지고 트레이는 8.498 mm 그대로다.
TRAY = {'name': 'peg_tray', 'type': 'tray',
        'position': {'x': 0.5, 'y': -0.1, 'z': 0.003},
        'entry_point': {'x': 0.5, 'y': -0.1, 'z': 0.028},
        'floor_point': {'x': 0.5, 'y': -0.1, 'z': 0.003},
        'depth': 0.025, 'inner_diameter': 0.017,
        'outer_extent_xy': [0.04, 0.04]}
# **안쪽을 모르는 자리** — 실제 파일이 아니라 합성이다. 실제 값을 쓰면 나중에 그것을
# 재서 채웠을 때 시험이 깨진다 (동작이 아니라 데이터 상태를 시험하는 것이다).
UNMEASURED = {'name': 'unmeasured', 'type': 'tray',
              'position': {'x': 0.3, 'y': 0.2, 'z': 0.003},
              'entry_point': {'x': 0.3, 'y': 0.2, 'z': 0.028},
              'outer_extent_xy': [0.04, 0.04]}
FIXTURES = {'peg_hole': HOLE, 'peg_tray': TRAY}

PEG_HALF = 0.025          # 서 있는 50 mm peg 의 수직 반높이
UPRIGHT = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
LYING = {'x': 0.0, 'y': math.sin(math.pi / 4), 'z': 0.0, 'w': math.cos(math.pi / 4)}


def peg(x: float = 0.5, y: float = 0.0, z: float = 0.028,
        orientation: Optional[dict] = None) -> dict:
    return {'type': 'cylinder', 'dimensions': [0.05, 0.008],
            'pose': {'position': {'x': x, 'y': y, 'z': z},
                     'orientation': orientation or UPRIGHT}}


# ---------------------------------------------------------------- 기하 확인


def test_normal_grasp_passes_the_geometry_check() -> None:
    """정상 파지(간격 약 −54 mm)에서는 손끝이 상면 위에 남는다."""
    target = check_geometry(HOLE, -0.054, PEG_HALF, verbose=False)

    # 바닥 0.003 + peg 반높이 0.025 − (−0.054)  → peg 바닥이 구멍 바닥에 닿는다
    assert target == pytest.approx(0.003 + 0.025 + 0.054)
    assert target - FINGERTIP_OFFSET > top_z(HOLE)


def test_ridden_up_peg_is_refused_before_moving() -> None:
    """peg 이 그리퍼 안에서 밀려 올라가면 **움직이기 전에** 거부한다.

    그대로 밀어 넣으면 손가락을 안지름 17 mm 구멍에 넣어야 하고, 실제로 그 상태에서
    peg 이 튕겨 나간 적이 있다.
    """
    with pytest.raises(PegInHoleError, match='상면 아래') as exc:
        check_geometry(HOLE, -0.010, PEG_HALF, verbose=False)

    # 아직 쥐고 서 있다 — 놓으면 안 된다.
    assert exc.value.holding is True


def test_fixture_without_a_floor_cannot_be_inserted_into() -> None:
    """**바닥을 모르면 꽂지 않는다 — 0 으로 넘겨짚지 않는다.**

    바닥을 탁자면으로 가정하면 25 mm 를 더 내려가 peg 을 눌러 버린다. `fb_move_peg.py`
    가 실제로 그 자리에 `0.003` 을 넘겨짚고 있었다 — 값은 맞았지만 근거가 없었다.
    """
    with pytest.raises(PegInHoleError, match='floor_point'):
        check_geometry(UNMEASURED, -0.054, PEG_HALF, verbose=False)


# ---------------------------------------------------------------- 실효 바닥


def test_effective_floor_is_the_fixture_top_not_the_table() -> None:
    """구멍에 꽂힌 peg 을 잡을 때 바닥은 탁자면이 아니라 **구멍 상면**이다.

    물체 바닥(구멍 속 +0.003)으로 판단하면 칼라를 15 mm 파고든다 (2026-09-10 실측).
    """
    floor, source, unknown = floor_at(FIXTURES, 0.5, 0.0)

    assert floor == pytest.approx(0.028)
    assert source == 'peg_hole'
    assert unknown == []


def test_effective_floor_falls_back_to_the_table_away_from_fixtures() -> None:
    floor, source, _ = floor_at(FIXTURES, 0.2, 0.3)

    assert floor == pytest.approx(0.0)
    assert source is None


def test_unknown_footprint_is_reported_not_treated_as_clear() -> None:
    """"안 덮는다"와 "모른다"는 다르다 — 뭉개면 손끝이 그대로 부딪힌다."""
    blind = {'name': 'blind', 'position': {'x': 0.5, 'y': 0.0, 'z': 0.0},
             'entry_point': {'x': 0.5, 'y': 0.0, 'z': 0.05}}

    assert covers_xy(blind, 0.5, 0.0) is None
    _, _, unknown = floor_at({'blind': blind}, 0.5, 0.0)
    assert unknown == ['blind']


def test_grasp_height_keeps_the_fingertips_off_the_floor() -> None:
    """손끝 여유를 먼저 확보한다 — 파지 중심을 물체 중심에 맞추면 탁자를 파고든다."""
    height = grasp_height(peg(z=0.028), floor_z=0.028)

    assert height - FINGERTIP_OFFSET >= 0.028


# ---------------------------------------------------------------- 자세


def test_lying_peg_is_out_of_scope() -> None:
    assert tilt_deg(peg(orientation=UPRIGHT)) == pytest.approx(0.0, abs=1e-9)
    assert tilt_deg(peg(orientation=LYING)) == pytest.approx(90.0, abs=1e-6)


def test_vertical_extent_shrinks_when_the_peg_lies_down() -> None:
    """누운 50 mm peg 의 수직 크기는 길이가 아니라 **지름**이다.

    길이로 계산하면 바닥을 17 mm 낮게 잡아 손끝 목표가 탁자 아래로 내려간다.
    """
    assert vertical_half_extent(peg(orientation=UPRIGHT)) == pytest.approx(0.025)
    assert vertical_half_extent(peg(orientation=LYING)) == pytest.approx(0.008)


def test_grasp_orientation_is_absolute_and_points_down() -> None:
    """⚠️ 자세는 **절대값**이다 — 현재 자세를 이어받으면 16회 만에 22.3° 기운다."""
    q = down_with_yaw(GRASP_YAW)

    assert q['z'] == 0.0 and q['w'] == 0.0          # 접근축이 정확히 연직 하향
    assert math.hypot(q['x'], q['y']) == pytest.approx(1.0)


def test_grasp_yaw_is_the_wrist_solution_away_from_the_joint7_limit() -> None:
    """**부호가 중요하다.** 2지 그리퍼는 180° 대칭이라 ±π/2 가 같은 개폐축인데

    손목 해가 다르다 — 반대 값이면 `ready` 출발 시 joint7 이 상한까지 0.5° 로 붙어
    카테시안 계획이 12.5 % 에서 끊긴다.
    """
    assert GRASP_YAW == pytest.approx(-math.pi / 2.0)


# ---------------------------------------------------------------- 목적지 선택


def test_the_other_fixture_is_chosen_unambiguously() -> None:
    assert other_fixture(FIXTURES, 'peg_hole') == 'peg_tray'
    assert other_fixture(FIXTURES, 'peg_tray') == 'peg_hole'


def test_ambiguous_destination_asks_instead_of_guessing() -> None:
    """후보가 둘이면 **고르지 않는다** — 틀린 자리에 꽂는 것보다 묻는 편이 낫다."""
    three: Any = {**FIXTURES, 'peg_hole_b': dict(HOLE, name='peg_hole_b')}

    with pytest.raises(PegInHoleError, match='목적지를 정할 수 없다'):
        other_fixture(three, 'peg_hole')


# ---------------------------------------------- 정착 (2026-09-11 실패에서 나옴)


class _FakeTwin:
    """`ee_pose` 를 미리 정한 순서대로 돌려주는 가짜."""

    def __init__(self, sequence: list) -> None:
        self.sequence = list(sequence)
        self.reads = 0

    def read(self, name: str, *, require_ok: bool = True) -> Any:
        assert name == 'ee_pose'
        self.reads += 1
        z = self.sequence[min(self.reads - 1, len(self.sequence) - 1)]
        return {'pose': {'position': {'x': 0.5, 'y': 0.0, 'z': z}}}

    def read_raw(self, name: str) -> dict:
        from robot_twin_client import ops
        return {'quality': 'OK', 'value': self.read(name),
                'received_at': datetime.fromtimestamp(
                    ops.time.monotonic(), timezone.utc).isoformat()}


def test_wait_until_still_returns_only_after_motion_stops() -> None:
    """**고정 대기로는 얼마를 줘야 하는지 알 수 없다.**

    3 초를 줬더니 하강 뒤 오차를 7.55 mm 로 잘못 읽었고(실제 0.04 mm) 그 값으로 다음
    목표를 만들어 삽입이 실패했다 (2026-09-11).
    """
    from robot_twin_client.ops import wait_until_still

    twin = _FakeTwin([0.20, 0.15, 0.11, 0.0820, 0.0820, 0.0820, 0.0820, 0.0820])
    pose = wait_until_still(twin, timeout_sec=5.0, quiet_sec=0.3, poll_sec=0.05)

    assert pose is not None
    assert pose['pose']['position']['z'] == pytest.approx(0.0820)


def test_wait_until_still_gives_up_rather_than_lying() -> None:
    """멈추지 않으면 `None` 이다 — 움직이는 중의 값을 도달로 넘기지 않는다."""
    from robot_twin_client.ops import wait_until_still

    twin = _FakeTwin([0.20 - 0.01 * i for i in range(200)])
    assert wait_until_still(twin, timeout_sec=0.4, quiet_sec=0.3, poll_sec=0.05) is None


# ------------------------------------- 바닥 정렬 (2026-09-11 두 번째 실패에서 나옴)


def tilted(deg: float) -> dict:
    """+x 쪽으로 `deg` 만큼 기운 peg — y 축 둘레 회전."""
    half = math.radians(deg) / 2.0
    return peg(orientation={'x': 0.0, 'y': math.sin(half), 'z': 0.0,
                            'w': math.cos(half)})


def test_bottom_moves_away_from_the_centre_when_the_peg_tilts() -> None:
    """**구멍에 들어가는 것은 중심이 아니라 바닥 끝이다.**

    0.74° 는 눈에 안 보이지만 바닥을 **0.32 mm** 옮긴다 — 모따기 없는 트레이의 반경
    여유가 0.50 mm 뿐이라 그 하나로 한계에 닿는다.
    """
    from robot_twin_client.peg_in_hole import bottom_of

    upright = bottom_of(peg())
    assert upright[0] == pytest.approx(0.5)
    assert upright[2] == pytest.approx(0.028 - 0.025)

    b = bottom_of(tilted(0.74))
    assert abs(b[0] - 0.5) == pytest.approx(0.025 * math.sin(math.radians(0.74)), rel=1e-6)
    assert abs(b[0] - 0.5) * 1000 == pytest.approx(0.32, abs=0.01)


def test_axis_always_points_up() -> None:
    """뒤집힌 쿼터니언을 받아도 바닥을 위쪽으로 계산하지 않는다."""
    from robot_twin_client.peg_in_hole import axis_of

    assert axis_of(peg())[2] > 0
    assert axis_of(peg(orientation={'x': 1.0, 'y': 0.0, 'z': 0.0, 'w': 0.0}))[2] > 0


def test_entry_clearance_is_the_conservative_bore_value() -> None:
    """**모따기를 계산에 넣지 않는다** — 구멍에는 있고 트레이에는 없다.

    실측: 입구 z=+0.0250 에서 구멍은 반경 9.473 mm, 트레이는 8.498 mm 다. 모따기를
    믿으면 트레이에서 두 배 관대한 판정이 되어 그대로 입구에 걸린다.
    """
    from robot_twin_client.peg_in_hole import entry_clearance

    assert entry_clearance(HOLE, 0.008) == pytest.approx(0.0005)
    assert entry_clearance(TRAY, 0.008) == pytest.approx(0.0005)
    assert entry_clearance(UNMEASURED, 0.008) is None


# ------------------------------- 정렬 되먹임 (2026-09-11 구멍 성공/트레이 실패에서)


def test_align_margin_is_tighter_than_the_bare_clearance() -> None:
    """**여유 안에 드는 것만으로는 부족하다.**

    실측: 바닥 오차 **0.31 mm** 로 구멍(모따기 여유 1.47 mm)에는 들어갔고,
    **0.40 mm** 로 트레이(0.50 mm, 모따기 없음)에는 걸렸다. 0.40 은 0.50 안이지만
    날카로운 모서리에서는 못 들어간다 — 그래서 여유의 일부만 쓴다.
    """
    from robot_twin_client.peg_in_hole import ALIGN_MARGIN, entry_clearance

    allowed = entry_clearance(TRAY, 0.008) * ALIGN_MARGIN
    assert allowed == pytest.approx(0.0002)
    assert 0.00040 > allowed, '실패했던 0.40 mm 가 여전히 통과하면 안 된다'


def test_alignment_is_bounded() -> None:
    """**무한정 반복하지 않는다** — 흔들수록 peg 이 그리퍼 안에서 돌아앉는다.

    회복 시도에서 이동마다 약 2° 씩 기울었다(접촉이 없어도).
    """
    from robot_twin_client.peg_in_hole import ALIGN_PASSES

    assert 1 <= ALIGN_PASSES <= 4


class _SwingingTwin:
    """쥔 peg 이 **감쇠하지 않고** x 로 흔들리는 가짜 (2026-12-17 t1 실측의 모양).

    바닥 끝 = tcp + 고정 오프셋 + `amp · sin(2π t / period + phase)`. 시간은 `clock` 이 흐른다.
    """

    def __init__(self, clock, *, amp: float, phase: float, offset=(0.0003, 0.00004),
                 period: float = 1.85) -> None:
        self.clock = clock
        self.amp, self.phase, self.period = amp, phase, period
        self.offset = offset
        self.tcp = {'x': 0.49, 'y': 0.01, 'z': 0.15}
        self.moves = 0

    def go(self, x: float, y: float) -> None:
        self.tcp = {'x': x, 'y': y, 'z': self.tcp['z']}
        self.moves += 1

    def read_raw(self, name: str) -> dict:
        if name == 'ee_pose':
            return {'quality': 'OK', 'value': {'pose': {'position': dict(self.tcp)}}}
        swing = self.amp * math.sin(2 * math.pi * self.clock.now / self.period + self.phase)
        x = self.tcp['x'] + self.offset[0] + swing
        y = self.tcp['y'] + self.offset[1]
        return {'quality': 'OK', 'value': {'objects': {'peg': peg(x, y, 0.15 - 0.054)}}}


@pytest.mark.parametrize('phase', [0.0, math.pi / 2, math.pi, 3 * math.pi / 2])
def test_alignment_measures_the_swing_center_not_a_sample(monkeypatch, phase) -> None:
    """**흔들림은 한 주기 평균으로 잰다** — 위상에 상관없이 한 번에 맞는다.

    2026-12-17 t1 50회: 진폭 0.16~0.35 mm 가 구멍 정렬 기준 0.20 mm 와 같은 크기였고,
    표본 하나로 재서 9회가 '0.20~0.34 mm 에서 멈췄다' 로 거부됐다(보정마다 x 부호가 뒤집혔다).
    """
    from conftest import _FakeClock  # noqa: PLC0415
    clock = _FakeClock()
    monkeypatch.setattr(peg_in_hole, 'time', clock)
    twin = _SwingingTwin(clock, amp=0.00035, phase=phase)
    monkeypatch.setattr(peg_in_hole, '_go', lambda _t, x, y, z, **kw: twin.go(x, y))

    clearance = peg_in_hole.entry_clearance(HOLE, 0.008)
    _, _, error = peg_in_hole._align_bottom_over(twin, HOLE['entry_point'], clearance,
                                                 travel_z=0.15, verbose=False)

    assert error < 0.00005, f'흔들림 중심이 입구에 와야 한다 (남은 오차 {error * 1000:.3f} mm)'
    assert error < clearance * peg_in_hole.ALIGN_MARGIN
    assert twin.moves == 1, '한 번에 맞아야 한다 — 표본 하나였다면 위상만큼 빗나간다'


def test_one_measurement_spans_one_swing_period(monkeypatch) -> None:
    """측정 한 번이 주기 하나를 덮는다 — 짧으면 평균에 위상이 남는다."""
    from conftest import _FakeClock  # noqa: PLC0415
    clock = _FakeClock()
    monkeypatch.setattr(peg_in_hole, 'time', clock)
    twin = _SwingingTwin(clock, amp=0.0003, phase=0.0)

    held = peg_in_hole._measure_held(twin)

    period = peg_in_hole.SWING_PERIOD_SEC
    assert clock.now == pytest.approx(period, abs=peg_in_hole.SWING_SAMPLE_SEC)
    assert held['swing'] == pytest.approx(0.0003, rel=0.05)
    assert held['bottom'][0] - twin.tcp['x'] == pytest.approx(0.0003, abs=0.00002)


# ------------------------- 주기적 정지 견디기 (2026-09-11 왕복 반복에서 나옴)


class _StallingTwin:
    """처음 몇 번은 `STALE` 을 주고 그 뒤 `OK` 를 주는 가짜 — 주기적 정지를 흉내낸다."""

    def __init__(self, stale_reads: int) -> None:
        self.remaining = stale_reads
        self.reads = 0

    def read_raw(self, name: str) -> dict:
        self.reads += 1
        if self.remaining > 0:
            self.remaining -= 1
            return {'quality': 'STALE', 'reason': 'age 2100ms > 200ms'}
        return {'quality': 'OK', 'value': {'objects': {'peg': peg()}}}


def test_a_brief_stall_does_not_abort_the_task() -> None:
    """이 시뮬레이터는 **주기적으로 멈춘다** (실측 34초마다 약 2초).

    그때마다 중단하면 긴 작업이 거의 끝나지 않는다 — 왕복 반복 2회차에서 peg 을 쥔 채
    멈췄다.
    """
    from robot_twin_client.peg_in_hole import _read_scene

    twin = _StallingTwin(stale_reads=3)
    obj = _read_scene(twin)

    assert obj['pose']['position']['x'] == pytest.approx(0.5)
    assert twin.reads == 4, '낡은 동안 기다렸다가 다시 읽어야 한다'


def test_a_persistent_stall_is_still_an_error() -> None:
    """**영영 기다리지는 않는다** — 안 돌아오면 멈춘 것이 아니라 끊긴 것이다."""
    from robot_twin_client.peg_in_hole import _read

    twin = _StallingTwin(stale_reads=10_000)
    with pytest.raises(PegInHoleError, match='끊긴 것'):
        _read(twin, 'scene_objects', timeout_sec=0.5)


def test_stall_tolerance_is_several_times_the_measured_stall() -> None:
    """실측 정지가 최대 2.2초다 — 그보다 넉넉해야 '멈춤'과 '끊김'이 갈린다."""
    from robot_twin_client.peg_in_hole import STALE_TOLERANCE_SEC

    assert STALE_TOLERANCE_SEC >= 2.2 * 4


def test_unknown_destination_is_refused_before_touching_the_robot() -> None:
    """오타 하나로 집기까지 하면 안 된다.

    실측(2026-09-11): 검증이 `place_peg` 안에만 있어서, 없는 이름을 주면 **접근·하강·
    파지까지 한 뒤** 거부하고 peg 을 쥔 채 멈췄다. 헛동작이고, 쥔 상태는 사람이 풀어야
    한다.
    """
    from robot_twin_client import peg_in_hole

    calls: list = []

    class _Twin:
        def read_raw(self, name: str) -> dict:
            value = ({'objects': {'peg': peg()}} if name == 'scene_objects'
                     else {'fixtures': FIXTURES})
            return {'quality': 'OK', 'value': value}

    def _boom(*a, **k):
        calls.append('picked')
        raise AssertionError('로봇을 건드리기 전에 멈췄어야 한다')

    original = peg_in_hole.pick_peg
    peg_in_hole.pick_peg = _boom
    try:
        with pytest.raises(PegInHoleError, match='고정물이 없다'):
            peg_in_hole.move_peg(_Twin(), 'peg_hole_2', go_home=False, verbose=False)
    finally:
        peg_in_hole.pick_peg = original

    assert calls == [], '집기를 시도했다'


# ------------------------- 감쇠하지 않는 흔들림 (2026-12-09 실측에서 나옴)


def test_lift_speed_keeps_the_sway_small() -> None:
    """**들어올림 속도가 흔들림 크기를 정한다** — 감쇠하지 않으므로 넣은 만큼 남는다.

    실측(2026-12-09, 바닥 끝 x 폭): 0.03 → 0.03 mm, 0.12 → 0.21 mm, 0.30 → 0.43 mm.
    정렬은 흔들림을 기다리지 않고 표본 하나로 재므로(2026-12-16) 이 속도가 그 전제다.
    """
    from robot_twin_client.peg_in_hole import LIFT_VELOCITY_SCALING

    assert LIFT_VELOCITY_SCALING <= 0.06


def test_empty_gripper_retreats_faster_than_it_carries() -> None:
    """놓은 뒤 빈 그리퍼는 흔들 것이 없어 빠르게 올린다 — 쥔 채 들어올리기보다 빠르다."""
    from robot_twin_client.peg_in_hole import LIFT_VELOCITY_SCALING, RETREAT_VELOCITY_SCALING

    assert RETREAT_VELOCITY_SCALING == pytest.approx(0.15 * 1.7)
    assert RETREAT_VELOCITY_SCALING > LIFT_VELOCITY_SCALING


def test_carrying_moves_are_slower_than_empty_ones() -> None:
    """쥔 채 이송은 흔들림을 넣으므로 빈손 이동(0.15)보다 느리다."""
    from robot_twin_client.peg_in_hole import (RETREAT_VELOCITY_SCALING,
                                               TRAVERSE_VELOCITY_SCALING)

    assert TRAVERSE_VELOCITY_SCALING == pytest.approx(0.10)
    assert TRAVERSE_VELOCITY_SCALING < 0.15 < RETREAT_VELOCITY_SCALING


# ---------------------------------------------------------------- 바로잡기 시연(섭동)

GRASP_Z = 0.082      # 트레이에 꽂힌 peg 의 쥐는 높이(바닥 0.028 + 손끝 0.044 + 0.010)


def _pick_plans(seeds=range(300), **config) -> list:
    """seed 마다 집기 계획을 푼다 — (계획, peg) 짝. 섭동하지 않게 뽑힌 seed 는 빠진다."""
    obj = peg(0.45, 0.1, 0.028)
    plans = []
    for seed in seeds:
        perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0, **config), seed)
        plan = peg_in_hole.pick_detour_plan(perturbation, obj, GRASP_Z)
        if plan is not None:
            plans.append(plan)
    return plans


def test_pick_detour_stays_between_the_approach_and_just_above_the_grasp() -> None:
    plans = _pick_plans()
    assert len(plans) > 250
    floor = GRASP_Z + peg_in_hole.PICK_PERTURB_FLOOR_ABOVE_GRASP
    for plan in plans:
        assert floor - 1e-9 <= plan.z_c <= plan.z_p <= peg_in_hole.APPROACH_Z
        # D · C 는 바른 xy 로, 끝은 그대로 쥐는 자리다.
        assert plan.c_pose['position']['x'] == pytest.approx(0.45)
        assert plan.c_pose['position']['y'] == pytest.approx(0.1)


def test_a_low_pick_detour_keeps_the_peg_between_the_open_fingers() -> None:
    """손끝이 peg 윗면 근처까지 내려간 P 는 개폐축(world y) 변위가 패드 사이에 남아야 한다."""
    peg_top = 0.028 + PEG_HALF
    limit = (peg_in_hole.GRIPPER_OPEN_HALF_SPAN - 0.008
             - peg_in_hole.PICK_PERTURB_FINGER_MARGIN)
    low = [p for p in _pick_plans()
           if p.z_p - FINGERTIP_OFFSET < peg_top + peg_in_hole.PICK_PERTURB_TOP_CLEARANCE]
    assert low, 'the seeds should reach the low band'
    for plan in low:
        assert abs(plan.offset_m[1]) <= limit + 1e-9
    # 높은 P 는 제한이 없어 큰 y 변위도 나온다 — 제한이 낮은 P 에만 걸렸는지 본다.
    high = [p for p in _pick_plans() if p not in low]
    assert any(abs(p.offset_m[1]) > limit for p in high)


def test_place_detour_keeps_the_held_peg_above_every_fixture_top() -> None:
    gap = -0.054
    for seed in range(200):
        perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), seed)
        plan = peg_in_hole.place_detour_plan(perturbation, FIXTURES, 0.5, 0.0,
                                             peg_in_hole.TRAVEL_Z, gap, PEG_HALF)
        if plan is None:
            continue
        bottom = plan.z_c + gap - PEG_HALF
        assert bottom >= 0.028 + peg_in_hole.PLACE_PERTURB_BOTTOM_CLEARANCE - 1e-9
        assert plan.z_p <= peg_in_hole.TRAVEL_Z


def _fake_moves(monkeypatch, outputs: dict) -> list:
    """`_go` · `move_linear_verified` 를 흉내 — 목표만 기록하고 도달했다고 답한다."""
    sent: list = []

    def fake_verified(twin, pose, **kwargs):
        sent.append(pose['position'])
        return {'reached': True, 'result': {'status': 'COMPLETED', 'outputs': outputs}}
    monkeypatch.setattr(peg_in_hole, 'move_linear_verified', fake_verified)
    return sent


def test_detour_masks_only_the_perturbing_move(monkeypatch) -> None:
    sent = _fake_moves(monkeypatch, {'operation_id': 'op-p'})
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), 3)
    plan = peg_in_hole.pick_detour_plan(perturbation, peg(0.45, 0.1, 0.028), GRASP_Z)

    peg_in_hole._run_detour(object(), plan, perturbation, velocity_scaling=0.25, holding=False,
                            verbose=False)

    # D · P · C 세 번 — 가린 것은 P 하나다(가짜가 모두 같은 id 를 내도 P 에서만 넘긴다).
    assert len(sent) == (3 if plan.d_pose is not None else 2)
    assert perturbation.masked_operations == ['op-p']
    assert perturbation.metadata()['complete'] is True


def test_a_detour_without_an_operation_id_stops_and_leaves_the_record_incomplete(
        monkeypatch) -> None:
    _fake_moves(monkeypatch, {})
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), 3)
    plan = peg_in_hole.pick_detour_plan(perturbation, peg(0.45, 0.1, 0.028), GRASP_Z)

    with pytest.raises(PegInHoleError, match='operation_id'):
        peg_in_hole._run_detour(object(), plan, perturbation, velocity_scaling=0.25,
                                holding=False, verbose=False)
    assert perturbation.metadata()['complete'] is False


# ---------------------------------------------------------------- 정지 없는 시연


def _fake_pick_world(monkeypatch) -> dict:
    """집기에 필요한 관측 · 이동 · 그리퍼를 흉내 — 이동의 `settle_sec` 와 대기를 기록한다."""
    log = {'settle': [], 'sleep': [], 'gripper': []}
    held = peg(0.5, -0.1, 0.028)
    monkeypatch.setattr(peg_in_hole, '_read_scene', lambda twin, **kw: held)
    monkeypatch.setattr(peg_in_hole, '_read_fixtures', lambda twin: FIXTURES)
    monkeypatch.setattr(peg_in_hole, '_tcp', lambda twin: {'x': 0.5, 'y': -0.1, 'z': 0.0826})

    def fake_verified(twin, pose, **kwargs):
        log['settle'].append(kwargs.get('settle_sec'))
        return {'reached': True, 'result': {'status': 'COMPLETED', 'outputs': {'operation_id': 'op'}}}
    monkeypatch.setattr(peg_in_hole, 'move_linear_verified', fake_verified)

    def fake_gripper(twin, target):
        log['gripper'].append(target)
        return {'at_goal': True, 'stalled': target == 'grasp'}
    monkeypatch.setattr(peg_in_hole, 'set_gripper', fake_gripper)
    monkeypatch.setattr(peg_in_hole.time, 'sleep', lambda sec: log['sleep'].append(sec))
    return log


def test_pause_free_pick_closes_without_waiting_to_settle(monkeypatch) -> None:
    log = _fake_pick_world(monkeypatch)

    peg_in_hole.pick_peg(object(), verbose=False, pause_free=True)

    # 접근 · 하강 모두 정착을 기다리지 않고, 쥔 뒤 고정 대기도 없다.
    assert log['settle'] == [0.0, 0.0]
    assert log['sleep'] == []
    assert log['gripper'] == ['open', 'grasp']


def test_the_default_pick_keeps_its_settle_and_wait(monkeypatch) -> None:
    """`robot-twin-peg` 의 동작은 그대로다 — 하강 뒤 정착을 확인하고 쥔 뒤 기다린다."""
    log = _fake_pick_world(monkeypatch)

    peg_in_hole.pick_peg(object(), verbose=False)

    assert log['settle'] == [0.0, peg_in_hole.SETTLE_SEC]
    assert 1.5 in log['sleep']


def test_pause_free_detour_does_not_settle_between_moves(monkeypatch) -> None:
    log = _fake_pick_world(monkeypatch)
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=1.0), 3)

    peg_in_hole.pick_peg(object(), verbose=False, perturbation=perturbation, pause_free=True)

    assert perturbation.masked_operations == ['op']
    assert set(log['settle']) == {0.0}


def _fake_offset_pick_world(monkeypatch) -> dict:
    """어긋난 쥐기 시험용 — 이동 목표와 가린 이동(P)을 기록한다. peg 은 (0.5, -0.1)."""
    log = _fake_pick_world(monkeypatch)
    log['go'], log['verified'] = [], []

    def fake_go(twin, x, y, z, **kwargs):
        log['go'].append((x, y, z))
        return {}
    monkeypatch.setattr(peg_in_hole, '_go', fake_go)

    def fake_verified(twin, pose, **kwargs):
        q = pose['position']
        log['verified'].append((q['x'], q['y'], q['z']))
        return {'reached': True, 'result': {'status': 'COMPLETED', 'outputs': {'operation_id': 'op-g'}}}
    monkeypatch.setattr(peg_in_hole, 'move_linear_verified', fake_verified)
    return log


def test_offset_grasp_descends_over_the_center_then_masks_the_offset_move(monkeypatch) -> None:
    log = _fake_offset_pick_world(monkeypatch)
    perturbation = EpisodePerturbation.for_episode(
        PerturbConfig(prob=0.0, grasp_offset_prob=1.0), 3)

    peg_in_hole.pick_peg(object(), verbose=False, perturbation=perturbation, pause_free=True)

    plan = perturbation.plans['grasp']
    height = peg_in_hole.grasp_height(peg(0.5, -0.1, 0.028), 0.028)
    # 접근 → D(중심 위, 쥐는 높이 + 10 mm). 쥐는 자리 하강은 `_go` 로 가지 않는다.
    assert log['go'][-1] == pytest.approx((0.5, -0.1, height + peg_in_hole.GRASP_OFFSET_PRE_Z))
    # P 하나만 가린다 — 어긋난 자리, 낮춘 높이.
    assert log['verified'] == [pytest.approx((0.5 + plan.offset_m[0], -0.1 + plan.offset_m[1],
                                              height - plan.low_m))]
    assert perturbation.masked_operations == ['op-g']
    assert perturbation.metadata()['complete'] is True
    assert log['gripper'] == ['open', 'grasp']


def test_offset_grasp_after_a_low_correction_does_not_climb_back(monkeypatch) -> None:
    """바로잡기 C 가 이미 D 높이 아래면 D 를 건너뛴다 — 올라가는 이동을 넣지 않는다."""
    log = _fake_offset_pick_world(monkeypatch)
    perturbation = EpisodePerturbation.for_episode(
        PerturbConfig(prob=0.0, grasp_offset_prob=1.0), 3)
    plan = perturbation.grasp_offset()
    height = 0.082

    peg_in_hole._run_offset_grasp_descent(object(), plan, perturbation, x=0.5, y=-0.1,
                                          height=height, from_z=height + 0.005, verbose=False)

    assert log['go'] == []
    assert len(log['verified']) == 1


def test_offset_grasp_off_keeps_the_plain_descent(monkeypatch) -> None:
    log = _fake_offset_pick_world(monkeypatch)
    perturbation = EpisodePerturbation.for_episode(PerturbConfig(prob=0.0), 3)

    peg_in_hole.pick_peg(object(), verbose=False, perturbation=perturbation, pause_free=True)

    height = peg_in_hole.grasp_height(peg(0.5, -0.1, 0.028), 0.028)
    assert log['go'][-1] == pytest.approx((0.5, -0.1, height))
    assert log['verified'] == []
    assert perturbation.masked_operations == []


def _fake_align_world(monkeypatch, offset: tuple) -> list:
    """정렬 측정 · 이동을 흉내 — 바닥 끝은 언제나 tcp 목표 + `offset` 이다. 이동 목표를 기록한다."""
    moves = []
    monkeypatch.setattr(peg_in_hole, '_measure_held', lambda twin: {
        'offset': offset, 'bottom': (0.0, 0.0), 'swing': 0.0001, 'tilt': 0.5, 'samples': 37,
        'obj': None})
    monkeypatch.setattr(peg_in_hole, '_go', lambda twin, x, y, z, **kw: moves.append((x, y, z)))
    return moves


def test_realign_after_the_detour_does_not_move_when_the_aim_already_fits(monkeypatch) -> None:
    moves = _fake_align_world(monkeypatch, (0.0004, -0.0003))
    entry = {'x': 0.5, 'y': 0.1, 'z': 0.028}
    aim = (0.5 - 0.0004, 0.1 + 0.0003 + 0.0001)

    x, y, error = peg_in_hole._align_bottom_over(object(), entry, 0.0005, travel_z=0.2,
                                                 verbose=False, aim=aim)

    assert moves == []
    assert (x, y) == aim
    assert error == pytest.approx(0.0001)


def test_realign_after_the_detour_still_moves_when_the_aim_is_off(monkeypatch) -> None:
    moves = _fake_align_world(monkeypatch, (0.0, 0.0))
    entry = {'x': 0.5, 'y': 0.1, 'z': 0.028}

    peg_in_hole._align_bottom_over(object(), entry, 0.0005, travel_z=0.2, verbose=False,
                                   aim=(0.5, 0.1 + 0.001))

    assert moves[0] == pytest.approx((0.5, 0.1, 0.2))


def _fake_release_world(monkeypatch, peg_z: float) -> list:
    log = []
    monkeypatch.setattr(peg_in_hole, 'set_gripper', lambda twin, target: log.append(target))
    monkeypatch.setattr(peg_in_hole, '_go',
                        lambda twin, x, y, z, **kw: log.append(('go', z, kw.get('settle'))))
    monkeypatch.setattr(peg_in_hole, '_read_scene', lambda twin, **kw: peg(0.5, 0.1, peg_z))
    monkeypatch.setattr(peg_in_hole.time, 'sleep', lambda sec: log.append(('sleep', sec)))
    return log


def test_pause_free_release_opens_then_retreats_without_waiting(monkeypatch) -> None:
    log = _fake_release_world(monkeypatch, 0.0285)
    entry = {'x': 0.5, 'y': 0.1, 'z': 0.028}

    result = peg_in_hole._release_then_check(object(), 'peg_tray', entry, 0.5, 0.1,
                                             verbose=False)

    assert log == ['open', ('go', peg_in_hole.APPROACH_Z, False)]
    assert result['seated'] and result['error_m']['z'] == pytest.approx(0.0005)


def test_pause_free_release_reports_an_unseated_peg_as_already_released(monkeypatch) -> None:
    _fake_release_world(monkeypatch, 0.040)

    with pytest.raises(peg_in_hole.PegInHoleError) as exc:
        peg_in_hole._release_then_check(object(), 'peg_tray', {'x': 0.5, 'y': 0.1, 'z': 0.028},
                                        0.5, 0.1, verbose=False)
    assert exc.value.holding is False


def test_a_peg_standing_on_the_table_beside_the_fixture_is_not_seated(monkeypatch) -> None:
    """높이만 보면 통과하는 자리다 — 2026-12-20 에 수평 105 mm · 높이 −2.03 mm 를 성공으로 셌다."""
    _fake_release_world(monkeypatch, 0.028 - 0.00203)

    with pytest.raises(peg_in_hole.PegInHoleError, match='수평 105'):
        peg_in_hole._release_then_check(object(), 'peg_hole',
                                        {'x': 0.5 - 0.0322, 'y': 0.1 + 0.1004, 'z': 0.028},
                                        0.5, 0.1, verbose=False)


# ---------------------------------------------------------------- 빠른 들어올림


class _StopAfterLift(Exception):
    """들어올림 뒤 정렬에서 시험을 끝낸다."""


def _lift_moves(monkeypatch, pause_free: bool) -> list:
    """`place_peg` 의 들어올림 이동만 기록한다 — (z, velocity_scaling)."""
    moves = []
    monkeypatch.setattr(peg_in_hole, '_read_fixtures', lambda twin: FIXTURES)
    monkeypatch.setattr(peg_in_hole, '_read_scene', lambda twin, **kw: peg(0.5, -0.1, 0.028))
    monkeypatch.setattr(peg_in_hole, '_tcp', lambda twin: {'x': 0.5, 'y': -0.1, 'z': 0.082})
    monkeypatch.setattr(peg_in_hole, '_go',
                        lambda twin, x, y, z, **kw: moves.append((z, kw['velocity_scaling'])))

    def stop(*args, **kwargs):
        raise _StopAfterLift
    monkeypatch.setattr(peg_in_hole, '_align_bottom_over', stop)
    with pytest.raises(_StopAfterLift):
        peg_in_hole.place_peg(object(), 'peg_hole', -0.054, verbose=False, pause_free=pause_free)
    return moves


def test_pause_free_lift_is_one_fast_move(monkeypatch) -> None:
    """이음매가 있으면 그 높이에 준정지가 남아 정책이 거기서 멈춘다(2026-12-21)."""
    moves = _lift_moves(monkeypatch, pause_free=True)

    assert moves == [(peg_in_hole.TRAVEL_Z, peg_in_hole.PAUSE_FREE_LIFT_VELOCITY_SCALING)]
    assert peg_in_hole.PAUSE_FREE_LIFT_VELOCITY_SCALING == pytest.approx(0.30)


def test_the_default_lift_is_unchanged(monkeypatch) -> None:
    """`robot-twin-peg` 는 그대로 한 번에 느리게 올린다."""
    moves = _lift_moves(monkeypatch, pause_free=False)

    assert moves == [(peg_in_hole.TRAVEL_Z, peg_in_hole.LIFT_VELOCITY_SCALING)]
