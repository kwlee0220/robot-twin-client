"""바로잡기 시연의 섭동 계획 — 하강 경로에 '빗나갔다 바로잡는' 두 연산을 끼운다.

    깨끗한 하강:  above ──────────────────────────────▶ final
    섭동 하강:    above ─▶ D(하강) ─▶ P(섭동) ─▶ C(바로잡기) ─▶ final

- **D** 는 바른 xy · yaw 그대로 높이 ``z_p`` 까지 수직으로 내려간다. 깨끗한 하강의 앞부분과
  같은 동작이라 가리지 않는다. 하강할 거리가 ``min_descent_m`` 보다 작으면 건너뛴다.
  P 에 하강을 섞으면 가림 구간이 길어져(파일럿 실측 P 2.1~3.9 s, 가린 원소 16~21 %) 바른
  하강까지 학습에서 빠진다 — 그래서 둘로 나눈다(2026-12-14).
- **P** 는 높이 ``z_p`` 에서 xy 를 ``d``, yaw 를 ``ψ`` 만큼 비튼 점으로 **수평으로** 간다.
  학습 레이블에서 가릴 연산이라, 그 ``operation_id`` 를 에피소드 metadata 의
  ``perturbation.masked_operations`` 에 남긴다. export 가 P 의 시작부터 **다음 연산(C)의 시작
  직전까지** 를 `is_pad` 로 가린다.
- **C** 는 P 에서 바른 xy · yaw 로, ``Δz`` 만큼 더 내려간 점으로 간다. 레이블에 남는다 —
  정책이 "어긋나 보이면 이쪽으로 고쳐라"를 영상과 함께 배운다.

설계: rdfp_ws ``docs/learning/fb_바로잡기_시연_수집_설계.md``.

**어긋난 쥐기**(``grasp_offset_prob``, 2026-12-19) — 집기의 마지막 하강을 peg 중심에서 2~7 mm
비키고 0~5 mm 낮은 자리로 보내(P, 가린다) **바로잡지 않고 그대로 쥐고 들어올린다**. 바로잡기
시연이 "빗나가면 돌아와라"를 가르친다면 이것은 "어긋나게 쥐었어도 곧장 들어올려라"를 가르친다 —
2026-12-19 평가에서 정책이 2~9 mm 어긋나게 쥔 뒤(peg 3~4° 기울어짐, 시연은 0.0 mm · 1° 이하)
옆으로 밀며 조금씩 올리다 트레이 벽에 걸리거나 들어올리지 않았다. 같은 어긋남에서 곧장 들어올리면
빠진다는 것은 스크립트로 확인했다(10/10). 난수는 집기 · 놓기를 다 뽑은 **뒤에** 뽑으므로 켜도
기존 섭동은 같은 seed 에서 그대로다.

**난수는 배치 seed 와 따로 둔다** (``seed + 1``). 같은 배치를 섭동 유무만 바꿔 다시 모을 수
있게 하기 위해서다. 단계(집기 · 놓기)마다 **원시 균등 난수를 미리 다섯 개씩 뽑아 두고**,
실제 좌표는 쓰는 순간 그 단계의 높이 범위에 맞춰 푼다 — 놓을 높이는 물린 위치를 잰 뒤에야
정해지지만, 그것 때문에 뽑는 순서가 바뀌면 같은 seed 가 다른 섭동을 낸다.
"""

from __future__ import annotations

from typing import Callable, Optional, Sequence

import math
import random
from dataclasses import dataclass, field

from .geometry import down_with_yaw, yaw_of

#: metadata ``perturbation`` 의 형식 버전. export 가 모르는 값이면 거부한다.
PERTURBATION_VERSION = 1


@dataclass(frozen=True)
class PerturbConfig:
    """섭동 분포와 안전 여유 (설계 §3.2 · §3.3)."""

    #: 단계(집기 · 놓기)마다 섭동할 확률.
    prob: float = 0.5
    #: 가로 변위 크기의 범위(m). 실측 정책 오차 4~44 mm 를 덮는다.
    min_offset_m: float = 0.005
    max_offset_m: float = 0.035
    #: yaw 섭동의 최대 크기(°). 실측 3~4°.
    max_yaw_deg: float = 6.0
    #: P · C 의 손끝(TCP) 높이 하한을 대상 윗면보다 이만큼 위로 둔다(m).
    floor_margin_m: float = 0.02
    #: C 가 P 에서 더 내려가는 양의 상한(m).
    correction_descent_m: float = 0.015
    #: 이웃 물체 발자국에서 P 가 떨어져야 하는 거리(m).
    neighbor_margin_m: float = 0.03
    #: D(섭동 전 하강)를 넣는 최소 하강 거리(m). 이보다 짧으면 D 를 건너뛰고 P 가 바로 간다.
    min_descent_m: float = 0.002
    #: 이웃 조건을 만족하는 방향을 찾는 최대 시도 수. 다 실패하면 그 단계는 섭동하지 않는다.
    max_tries: int = 10
    #: 어긋난 쥐기를 할 확률. 0 이면 끈다(뽑기는 하므로 다른 단계의 난수는 그대로다).
    grasp_offset_prob: float = 0.0
    #: 어긋난 쥐기의 가로 변위 크기 범위(m). 2026-12-19 평가의 쥐는 순간 어긋남 2~9 mm 를 덮는다.
    grasp_offset_min_m: float = 0.002
    grasp_offset_max_m: float = 0.007
    #: 쥐는 높이보다 낮게 쥐는 양의 상한(m). 평가는 시연보다 3~6 mm 낮게 쥐었다.
    grasp_offset_max_low_m: float = 0.005

    def __post_init__(self) -> None:
        if not 0.0 <= self.prob <= 1.0:
            raise ValueError('prob must be within [0, 1]')
        if not 0.0 <= self.min_offset_m <= self.max_offset_m:
            raise ValueError('need 0 <= min_offset_m <= max_offset_m')
        if min(self.max_yaw_deg, self.floor_margin_m, self.correction_descent_m,
               self.min_descent_m) < 0:
            raise ValueError('max_yaw_deg, floor_margin_m, correction_descent_m and min_descent_m '
                             'must be >= 0')
        if self.max_tries < 1:
            raise ValueError('max_tries must be >= 1')
        if not 0.0 <= self.grasp_offset_prob <= 1.0:
            raise ValueError('grasp_offset_prob must be within [0, 1]')
        if not 0.0 <= self.grasp_offset_min_m <= self.grasp_offset_max_m:
            raise ValueError('need 0 <= grasp_offset_min_m <= grasp_offset_max_m')
        if self.grasp_offset_max_low_m < 0:
            raise ValueError('grasp_offset_max_low_m must be >= 0')


@dataclass(frozen=True)
class Obstacle:
    """P 가 피해야 할 이웃 물체 — 중심 xy 와 발자국 반지름(m)."""

    x: float
    y: float
    radius: float


@dataclass
class StageDraw:
    """한 단계의 원시 난수. 좌표로 푸는 것은 :meth:`EpisodePerturbation.plan` 이 한다."""

    apply: bool
    magnitude: float          # [0, 1) → min..max 변위
    yaw: float                # [0, 1) → -max..+max yaw
    height: float             # [0, 1) → z_min..z_above
    directions: list          # max_tries 개의 [0, 1) → 방위각


@dataclass
class GraspOffsetDraw:
    """어긋난 쥐기의 원시 난수."""

    apply: bool
    magnitude: float          # [0, 1) → min..max 변위
    direction: float          # [0, 1) → 방위각
    low: float                # [0, 1) → 0..max_low


@dataclass(frozen=True)
class GraspOffsetPlan:
    """풀린 어긋난 쥐기 — 쥐는 자리를 peg 중심에서 옮기는 양(m)."""

    offset_m: tuple
    low_m: float

    def record(self) -> dict:
        """metadata 에 남길 분석용 값."""
        return {'d_mm': [round(self.offset_m[0] * 1000, 2), round(self.offset_m[1] * 1000, 2)],
                'low_mm': round(self.low_m * 1000, 2)}


@dataclass(frozen=True)
class StagePlan:
    """풀린 한 단계의 섭동 — D · P · C 목표(손끝 기준)와 기록용 값.

    ``d_pose`` 가 None 이면 하강할 거리가 짧아 D 를 건너뛴다.
    """

    stage: str
    p_pose: dict
    c_pose: dict
    offset_m: tuple
    yaw_deg: float
    z_p: float
    z_c: float
    d_pose: Optional[dict] = None

    def record(self) -> dict:
        """metadata 에 남길 분석용 값. ``descent`` 는 D 를 넣었는지다."""
        return {'d_mm': [round(self.offset_m[0] * 1000, 2), round(self.offset_m[1] * 1000, 2)],
                'yaw_deg': round(self.yaw_deg, 3), 'z_p': round(self.z_p, 4),
                'z_c': round(self.z_c, 4), 'descent': self.d_pose is not None}


@dataclass
class EpisodePerturbation:
    """에피소드 하나의 섭동 — 계획을 내주고, 가릴 연산을 모으고, metadata 를 만든다.

    ``complete`` 가 False 면 export 가 그 에피소드를 뺀다 — P 의 ``operation_id`` 를 못 얻었거나
    P · C 도중에 멈춰, 가릴 연산을 빠짐없이 지목했다고 장담할 수 없을 때다.
    """

    config: PerturbConfig
    seed: int
    draws: dict = field(default_factory=dict)
    plans: dict = field(default_factory=dict)
    masked_operations: list = field(default_factory=list)
    complete: bool = True
    #: P · C 를 실행하는 중인가 — 예외로 빠져나가면 True 로 남아 기록이 미완으로 나간다.
    in_detour: bool = False
    note: Optional[str] = None

    @classmethod
    def for_episode(cls, config: PerturbConfig, seed: int) -> 'EpisodePerturbation':
        """배치 seed 에서 섭동 난수를 뽑는다 — 배치용 난수와 섞이지 않게 ``seed + 1`` 로."""
        rng = random.Random(seed + 1)
        draws = {}
        for stage in ('pick', 'place'):
            draws[stage] = StageDraw(apply=rng.random() < config.prob, magnitude=rng.random(),
                                     yaw=rng.random(), height=rng.random(),
                                     directions=[rng.random() for _ in range(config.max_tries)])
        # 어긋난 쥐기는 **마지막에** 뽑는다 — 앞에 끼우면 집기 · 놓기 난수가 밀린다.
        draws['grasp'] = GraspOffsetDraw(apply=rng.random() < config.grasp_offset_prob,
                                         magnitude=rng.random(), direction=rng.random(),
                                         low=rng.random())
        return cls(config=config, seed=seed, draws=draws)

    def grasp_offset(self) -> Optional[GraspOffsetPlan]:
        """어긋난 쥐기의 변위를 푼다. 하지 않게 뽑혔으면 None.

        방향은 제한하지 않는다 — 7 mm 는 열린 패드 사이 여유(반폭 39 − peg 반지름 8 mm)보다
        훨씬 작아 개폐축 방향이어도 손가락이 peg 위에 얹히지 않는다.
        """
        draw = self.draws.get('grasp')
        if draw is None or not draw.apply:
            return None
        cfg = self.config
        magnitude = cfg.grasp_offset_min_m + draw.magnitude * (cfg.grasp_offset_max_m
                                                               - cfg.grasp_offset_min_m)
        angle = 2.0 * math.pi * draw.direction
        plan = GraspOffsetPlan(offset_m=(magnitude * math.cos(angle), magnitude * math.sin(angle)),
                               low_m=draw.low * cfg.grasp_offset_max_low_m)
        self.plans['grasp'] = plan
        return plan

    def plan(self, stage: str, *, final: dict, z_above: float, floor_z: float,
             obstacles: Sequence[Obstacle] = (),
             accept: Optional[Callable[[float, float, float], bool]] = None
             ) -> Optional[StagePlan]:
        """``stage`` 의 P · C 목표를 푼다. 섭동하지 않으면 None.

        Args:
            final: 섭동 뒤 최종 하강 목표(손끝 기준 pose) — 바른 xy · yaw 가 여기서 온다.
            z_above: 접근 지점(이송 높이)의 손끝 z. P 높이의 상한이다.
            floor_z: P · C 의 손끝 높이 하한 — 대상 윗면 + 여유.
            obstacles: P 의 xy 가 들어가면 안 되는 이웃 물체.
            accept: ``(dx, dy, z_p)`` 를 받아 그 변위를 써도 되는지 답한다 — 이웃 발자국으로
                나타낼 수 없는 조건(펑션베이 집기: 낮은 P 에서 peg 가 열린 손가락 사이에 남는가)을
                호출자가 준다. 방향 후보마다 이웃 조건과 함께 본다.
        """
        draw = self.draws[stage]
        if not draw.apply:
            return None
        cfg = self.config
        if z_above <= floor_z:
            self.note = f'{stage}: no room between floor {floor_z:.3f} and approach {z_above:.3f}'
            return None

        x, y = final['position']['x'], final['position']['y']
        magnitude = cfg.min_offset_m + draw.magnitude * (cfg.max_offset_m - cfg.min_offset_m)
        # 높이는 방향과 무관하게 먼저 푼다 — `accept` 가 높이에 따라 허용 방향을 바꾼다.
        z_p = floor_z + draw.height * (z_above - floor_z)
        offset = None
        for u in draw.directions:
            angle = 2.0 * math.pi * u
            dx, dy = magnitude * math.cos(angle), magnitude * math.sin(angle)
            if not all(math.hypot(x + dx - o.x, y + dy - o.y) >= o.radius + cfg.neighbor_margin_m
                       for o in obstacles):
                continue
            if accept is not None and not accept(dx, dy, z_p):
                continue
            offset = (dx, dy)
            break
        if offset is None:
            self.note = f'{stage}: no direction satisfies the neighbor and caller constraints'
            return None

        z_c = z_p - min(cfg.correction_descent_m, z_p - floor_z)
        yaw = yaw_of(final['orientation'])
        psi = (2.0 * draw.yaw - 1.0) * cfg.max_yaw_deg
        p_pose = {'position': {'x': x + offset[0], 'y': y + offset[1], 'z': z_p},
                  'orientation': down_with_yaw(yaw + math.radians(psi))}
        c_pose = {'position': {'x': x, 'y': y, 'z': z_c},
                  'orientation': dict(final['orientation'])}
        d_pose = None
        if z_above - z_p >= cfg.min_descent_m:
            d_pose = {'position': {'x': x, 'y': y, 'z': z_p},
                      'orientation': dict(final['orientation'])}
        plan = StagePlan(stage=stage, p_pose=p_pose, c_pose=c_pose, offset_m=offset,
                         yaw_deg=psi, z_p=z_p, z_c=z_c, d_pose=d_pose)
        self.plans[stage] = plan
        return plan

    def mask(self, operation_id: Optional[str]) -> bool:
        """P 의 ``operation_id`` 를 가릴 목록에 더한다. 비었으면 기록을 미완으로 두고 False."""
        if isinstance(operation_id, str) and operation_id:
            self.masked_operations.append(operation_id)
            return True
        self.complete = False
        return False

    def metadata(self) -> dict:
        """에피소드 metadata 의 ``perturbation`` 값. 섭동하지 않은 에피소드도 남긴다."""
        body = {'version': PERTURBATION_VERSION,
                'masked_operations': list(self.masked_operations),
                'complete': bool(self.complete and not self.in_detour),
                'prob': self.config.prob,
                'perturb_seed': self.seed + 1}
        for stage in ('pick', 'place'):
            plan = self.plans.get(stage)
            body[stage] = plan.record() if plan else None
        # 켠 수집에만 남긴다 — 끈 수집의 metadata 는 이 기능 이전과 같다.
        if self.config.grasp_offset_prob > 0:
            plan = self.plans.get('grasp')
            body['grasp'] = plan.record() if plan else None
            body['grasp_offset_prob'] = self.config.grasp_offset_prob
        if self.note:
            body['note'] = self.note
        return body


def footprint_radius(obj: dict) -> float:
    """물체를 위에서 본 발자국을 덮는 원의 반지름(m).

    `SolidPrimitive` 순서: box [x, y, z] → 반대각, cylinder [높이, 반지름] → 반지름.
    """
    kind = obj.get('type', 'box')
    dims = obj['dimensions']
    if kind == 'box':
        return math.hypot(float(dims[0]), float(dims[1])) / 2.0
    if kind in ('cylinder', 'cone'):
        return float(dims[1])
    if kind == 'sphere':
        return float(dims[0])
    raise ValueError(f'cannot compute footprint for type {kind!r}')
