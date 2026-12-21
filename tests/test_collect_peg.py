"""펑션베이 peg 수집 — 경계를 빠뜨리지 않고, 실패한 회에 peg 를 떨어뜨리지 않는다.

`collect` 와 같은 경계 규칙에 펑션베이만의 두 가지를 더 본다: 리셋 결과의 `in` 으로 목적지를
정하는가, 실패한 회에 그리퍼를 열지 않는가(고정물 밖에서 놓으면 r2 는 탁자를 뚫고 떨어진다).
"""

from __future__ import annotations

import pytest

from conftest import FakeTwin
from robot_twin_client import collect_peg
from robot_twin_client.peg_in_hole import PegInHoleError
from robot_twin_client.perturb import PERTURBATION_VERSION, PerturbConfig

PLACED = [{'name': 'peg_hole', 'type': 'mesh', 'position': {'x': 0.40, 'y': 0.05, 'z': 0.0}},
          {'name': 'peg_tray', 'type': 'mesh', 'position': {'x': 0.42, 'y': -0.04, 'z': 0.0}},
          {'name': 'peg', 'type': 'cylinder', 'position': {'x': 0.42, 'y': -0.04, 'z': 0.0},
           'in': 'peg_tray'}]
ERROR = {'x': 0.0001, 'y': 0.0, 'z': 0.0}


@pytest.fixture
def moves(monkeypatch: pytest.MonkeyPatch) -> list:
    """리셋은 `PLACED` 를 돌려주고, `move_peg` 는 호출만 기록하고 성공한다."""
    calls: list = []
    monkeypatch.setattr(collect_peg, 'reset_scene', lambda twin, scene, seed: PLACED)

    def fake_move(twin, destination, *, go_home, verbose, perturbation=None, pause_free=False):
        calls.append({'destination': destination, 'go_home': go_home, 'pause_free': pause_free})
        if perturbation is not None:
            calls[-1]['perturbation'] = perturbation
        return {'destination': destination, 'seated': True, 'error_m': ERROR, 'source': 'peg_tray'}
    monkeypatch.setattr(collect_peg, 'move_peg', fake_move)
    return calls


def _ops(twin: FakeTwin) -> list:
    return [name for name, _ in twin.calls]


def _stop_inputs(twin: FakeTwin) -> list:
    return [inputs for name, inputs in twin.calls if name == 'stop_episode']


def test_destination_is_the_fixture_the_peg_did_not_start_in() -> None:
    assert collect_peg.destination_of(PLACED) == ('peg_tray', 'peg_hole')


@pytest.mark.parametrize('placed', [PLACED[:2], [dict(o) for o in PLACED[:2]] + [{'name': 'peg'}],
                                    PLACED + [{'name': 'peg_box', 'position': {}}]])
def test_destination_needs_a_hosted_peg_and_one_other_fixture(placed) -> None:
    with pytest.raises(ValueError):
        collect_peg.destination_of(placed)


def test_a_successful_episode_is_bounded_and_does_not_go_home(moves) -> None:
    twin = FakeTwin()

    results = collect_peg.collect(twin, times=1, seed=7)

    assert results[0]['ok'] and results[0]['episode']
    assert moves == [{'destination': 'peg_hole', 'go_home': False, 'pause_free': True}]
    assert _ops(twin) == ['start_session', 'start_episode', 'stop_episode', 'stop_session']
    stop = _stop_inputs(twin)[0]
    assert stop['outcome'] == 'success'
    assert stop['metadata']['seed'] == 7 and stop['metadata']['destination'] == 'peg_hole'
    assert stop['metadata']['placed'] == PLACED and stop['metadata']['error_m'] == ERROR


def test_a_failed_move_still_closes_the_episode_and_keeps_the_grip(moves, monkeypatch) -> None:
    """미착석은 쥔 채로 멈춘다 — 그리퍼를 열면 peg 가 고정물 밖으로 떨어진다."""
    def stalled(twin, destination, *, go_home, verbose, perturbation=None, pause_free=False):
        raise PegInHoleError('alignment stalled', holding=True)
    monkeypatch.setattr(collect_peg, 'move_peg', stalled)
    twin = FakeTwin()

    results = collect_peg.collect(twin, times=2, seed=1)

    assert [r['ok'] for r in results] == [False, False]
    assert all(r['episode'] and r['holding'] for r in results)
    assert _ops(twin).count('stop_episode') == 2
    assert 'move_gripper_to_target' not in _ops(twin)
    stop = _stop_inputs(twin)[0]
    assert stop['outcome'] == 'failure' and stop['metadata']['holding'] is True
    assert 'alignment stalled' in stop['metadata']['error']


def test_an_episode_that_could_not_be_opened_is_not_run(moves) -> None:
    twin = FakeTwin(failures={'start_episode': 'PRECONDITION_FAILED'})

    results = collect_peg.collect(twin, times=1)

    assert results[0]['ok'] is False and results[0]['episode'] is False
    assert moves == []
    assert _ops(twin)[-1] == 'stop_session'


def test_seeds_follow_the_run_seed(moves) -> None:
    twin = FakeTwin()

    results = collect_peg.collect(twin, times=3, seed=100)

    assert [r['seed'] for r in results] == [100, 101, 102]


def test_a_twin_without_fixtures_is_refused(monkeypatch, capsys) -> None:
    twin = FakeTwin(has_fixtures=False)
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    monkeypatch.setattr(collect_peg, 'RobotTwinClient', lambda **kwargs: twin)

    assert collect_peg.main(['--repeat', '1']) == 1
    assert 'fixtures' in capsys.readouterr().err
    assert 'start_session' not in _ops(twin)


def test_main_runs_and_reports_missing_episodes_by_exit_code(moves, monkeypatch, tmp_path) -> None:
    """에피소드가 빠진 회가 있으면 1 — 무인 수집이 종료 코드만 보고도 데이터가 모자란 것을 안다."""
    twin = FakeTwin(failures={'start_episode': 'PRECONDITION_FAILED'})
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    monkeypatch.setattr(collect_peg, 'RobotTwinClient', lambda **kwargs: twin)
    summary = tmp_path / 'summary.json'

    assert collect_peg.main(['--repeat', '2', '--seed', '3', '--summary-json', str(summary)]) == 1
    assert summary.exists()


def test_without_perturb_the_episode_carries_no_perturbation_key(moves) -> None:
    twin = FakeTwin()

    collect_peg.collect(twin, times=1, seed=7)

    assert 'perturbation' not in _stop_inputs(twin)[0]['metadata']
    assert 'perturbation' not in moves[0]


def test_perturb_hands_the_episode_plan_to_the_move_and_records_it(moves) -> None:
    """섭동하지 않게 뽑혀도 기록은 남는다 — export 가 옛 에피소드와 가를 수 있게."""
    twin = FakeTwin()

    results = collect_peg.collect(twin, times=2, seed=7, perturb=PerturbConfig(prob=0.0))

    assert [m['perturbation'].seed for m in moves] == [7, 8]
    for stop, result in zip(_stop_inputs(twin), results):
        record = stop['metadata']['perturbation']
        assert record['version'] == PERTURBATION_VERSION
        assert record['masked_operations'] == [] and record['complete'] is True
        assert result['perturbation'] == record


def test_perturb_options_are_validated_before_the_session_opens(monkeypatch, capsys) -> None:
    twin = FakeTwin()
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    monkeypatch.setattr(collect_peg, 'RobotTwinClient', lambda **kwargs: twin)

    assert collect_peg.main(['--perturb-prob', '1.5']) == 2
    assert '섭동 설정' in capsys.readouterr().err
    assert 'start_session' not in _ops(twin)


def test_learning_demos_are_pause_free_by_default_and_say_so(moves) -> None:
    """정지 없는 시연이 기본이다 — metadata 에 남겨 옛(정지 있는) 시연과 export 가 가를 수 있게."""
    twin = FakeTwin()

    collect_peg.collect(twin, times=1, seed=7)
    collect_peg.collect(twin, times=1, seed=8, pause_free=False)

    assert [m['pause_free'] for m in moves] == [True, False]
    assert [s['metadata']['pause_free'] for s in _stop_inputs(twin)] == [True, False]
    assert [s['metadata']['lift'] for s in _stop_inputs(twin)] == ['fast', 'slow']


def test_keep_pauses_turns_the_old_behaviour_back_on(moves, monkeypatch) -> None:
    twin = FakeTwin()
    twin.health = lambda: {'move_group': 'READY', 'variables': {'session_state': 'OK'}}
    monkeypatch.setattr(collect_peg, 'RobotTwinClient', lambda **kwargs: twin)

    assert collect_peg.main(['--repeat', '1', '--keep-pauses']) == 0
    assert moves[-1]['pause_free'] is False
