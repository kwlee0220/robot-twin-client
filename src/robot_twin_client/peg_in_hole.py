"""peg 을 한 고정물에서 다른 고정물로 **옮겨 넣는다** — 트윈 REST 만으로.

    robot-twin-peg                   # 반대쪽으로 (현재 위치에서 자동 판단)
    robot-twin-peg peg_tray          # 목적지를 명시
    robot-twin-peg --dry-run         # 판단만 하고 움직이지 않는다

`scripts/functionbay/fb_move_peg.py` 가 ROS 에 직접 붙어 하던 일을 옮긴 것이다.
**이 모듈은 ROS 를 모른다** — `scene_objects` · `fixtures` · `ee_pose` 를 읽고
`move_linear` · `move_gripper_to_target` 를 부를 뿐이다.

세 가지가 이 절차의 실체이며, 셋 다 *"집어서 옮긴다"* 만으로는 나오지 않는다.

**① 파지 오프셋 보정 — peg 을 정렬한다, 손이 아니다.**
그리퍼는 peg 을 정확히 중심에 물지 않는다 (실측 y 로 **−0.36 mm**). 반경 여유가
**0.5 mm** 뿐이라 그 0.36 mm 를 무시하면 안 들어간다 — 실제로 오프셋 +1.46 mm 를
무시했다가 입구 턱에 걸렸다. 쥔 상태에서 `peg − grasp_center` 를 재고
`목표 = 구멍중심 − 오프셋` 으로 지령한다.

**② 기하 사전 확인 — 손끝이 고정물 상면 위에 남는가.**
peg 이 그리퍼 안에서 밀려 올라가 있으면 완전 삽입에 **손가락을 구멍 안에 넣어야**
하는데 안지름이 17 mm 라 불가능하다. 그 상태로 밀어 넣다 peg 이 튕겨 나간 적이 있다.
**움직이기 전에** 막고 다시 잡으라고 알린다.

**③ 앉음 확인 — 놓기 전에 실제로 앉았는지 본다.**
안 앉은 채(눌렸거나 떠 있거나) 놓으면 **시뮬레이터가 물체를 씬 밖으로 튕겨낸다**
(x +188 mm, z −3900 m 까지 가속; 재현 4/4). 그리퍼 `effort` 로는 안 잡히고 물체
위치를 봐야 보인다. 펑션베이는 `/scene/reset` 이 없어 복구가 **시뮬레이터 재시작뿐**이라
미착석이면 **쥔 채로 두고** 실패를 돌려준다.

**다루는 것은 서 있는 peg 뿐이다** — 쓰러진 것은 범위 밖이며 거부한다.
"""

from __future__ import annotations

from typing import Any, Optional

import argparse
import math
import time

from .client import DEFAULT_BASE_URL, OperationFailed, RobotTwinClient
# `down_with_yaw` 는 기반 층에 있다(예전에는 여기 같은 식의 사본이 있었다). `__all__` 로 다시 내보낸다.
from .geometry import down_with_yaw
from .ops import move_linear_verified, move_to_named_target_verified, set_gripper
from .perturb import EpisodePerturbation, GraspOffsetPlan, StagePlan

OBJECT = 'peg'

# `grasp_center` 에서 실제 손끝까지 (그리퍼 열림 실측 39~40 mm, 충돌 메시 44 mm).
# **여유는 큰 쪽으로 잡는다** — 닫을수록 손가락이 세워져 44 mm 에 가까워진다.
FINGERTIP_OFFSET = 0.044
# 파지 지점에서 손끝이 바닥에서 떠 있어야 하는 최소 높이.
FINGERTIP_CLEARANCE = 0.010
# 접근 단계에서 물체 위에 두는 높이 (`grasp_center` 기준).
APPROACH_Z = 0.120
# 쥔 채 옮길 때의 높이.
TRAVEL_Z = 0.150

# peg 이 앉았다고 볼 높이 허용치. 구멍 깊이가 25 mm 라 3 mm 면 "들어갔다"와
# "턱에 걸렸다"를 확실히 가른다.
SEAT_TOL = 0.003
# 앉았다고 볼 수평 어긋남(m). **높이만으로는 가를 수 없다** — 고정물 밖 탁자에 선 peg 은 목표보다
# 약 3 mm 낮을 뿐이라 `SEAT_TOL` 안에 들 수 있다(2026-12-20: 105 mm 빗나간 peg 을 성공으로 셌다).
# 앉은 peg 의 실측 최대가 0.94 mm 다. 앉음을 가르는 값이지 정밀도를 재는 값이 아니다.
SEAT_LATERAL_TOL = 0.002
# 쥔 채로 이만큼 밀려 올라가면 어딘가에 닿은 것이다.
RIDE_LIMIT = 0.004
# 원기둥이 이보다 기울어져 있으면 서 있는 것으로 보지 않는다.
UPRIGHT_LIMIT_DEG = 15.0

# 상태가 **잠깐 낡은 것**을 얼마나 기다릴 것인가. 이 시뮬레이터는 주기적으로 멈춘다
# (실측 34초마다 약 2초, 나쁜 회차에서 최대 2.2초). 그때마다 중단하면 긴 작업이 거의
# 끝나지 않는다. 10초는 그 정지의 4배 이상이라 '멈춤'과 '끊김'을 가른다.
STALE_TOLERANCE_SEC = 10.0

# 정렬을 몇 번까지 되먹일 것인가. **무한정 반복하지 않는다** — 흔들수록 peg 이 그리퍼
# 안에서 돌아앉아 오히려 나빠진다 (회복 시도에서 이동마다 약 2° 씩 기울었다).
ALIGN_PASSES = 3
# 반경 여유의 몇 %  안으로 들어와야 내려가는가. 모따기 없는 트레이의 여유가 0.50 mm
# 뿐이라, 0.40 mm(80 %)로 내렸을 때 실제로 입구에 걸렸다.
ALIGN_MARGIN = 0.4

# **개루프 백엔드에서는 정착을 기다린 뒤에 판정한다.** 스트리밍은 반환이 도달을 뜻하지
# 않아서, 끝나자마자 읽으면 아직 움직이는 중의 값을 본다 — 실측(2026-09-09) 종료
# 1.5 초 뒤 z 오차가 64.8 mm 였는데 정착 후에는 −0.6 mm 였다.
#
# ⚠️ **이것은 고정 대기가 아니라 상한이다** — 실제로는 `ee_pose` 가 멈출 때까지 기다린다.
# 고정 3 초를 줬다가 하강 뒤 오차를 7.55 mm 로 잘못 읽었고(실제 0.04 mm), 그 값으로
# 다음 목표를 만들어 **삽입이 실패하고 peg 이 그리퍼 안에서 26° 기울었다** (2026-09-11).
SETTLE_SEC = 15.0

# 쥔 peg 을 들어올리는 속도 배율. **흔들림의 크기를 이 값이 정한다** — 그리퍼 안의 peg 은
# 들어올린 뒤 주기 약 1.8 초로 흔들리고 **감쇠하지 않아서**(20 초 동안 폭이 그대로),
# 들어올릴 때 들어간 만큼이 그대로 남는다. 실측(2026-12-09, `MMR-Build_261209` t1, 바닥
# 끝 x 폭): 0.03 → 0.03 mm, 0.12 → 0.21 mm, 0.30 → 0.43 mm. 0.06 은 들어올림 시간을
# 약 4 초 늘리는 대신 흔들림을 0.12 의 절반 아래로 둔다.
LIFT_VELOCITY_SCALING = 0.06

# 정지 없는 시연(`pause_free`)의 들어올림(2026-12-21) — **전체를 이 배율 한 번으로** 올린다. 속도
# 배율은 궤적 시간을 늘려 구현되므로 가속도가 배율의 **제곱**으로 준다. 0.06 이면 출발할 때마다
# "거의 제자리" 구간이 생기고, 그것이 학습되어 ACT 정책이 쥔 뒤 들어올리지 못했다. 첫 15 mm 만
# 0.30 으로 올리던 방식(2026-12-20)은 그 구간을 15 mm 높이로 옮겼을 뿐이다(준정지 1.86 s, 정책은
# 4~12 mm 들고 멈췄다). 한 번에 올리면 준정지가 0 이다. 흔들림은 커지지만(어긋나게 쥐면 중앙값
# ±1.9 mm) 정렬이 한 주기를 평균해 삽입은 6/6 이었다(rdfp_ws
# docs/learning/fb_peg_ACT_정책_진단_이력.md §5.2).
PAUSE_FREE_LIFT_VELOCITY_SCALING = 0.30

# peg 을 **쥐고 옮기는** 이송 속도 배율 — 정렬 보정 이동도 이 값이다. 들어올림처럼 이송도
# 감쇠하지 않는 흔들림을 넣으므로 다른 이동(0.15)보다 낮춘다(2026-12-09 요청).
TRAVERSE_VELOCITY_SCALING = 0.10

# peg 을 놓은 뒤 **빈 그리퍼**를 들어올리는 속도 배율. 쥔 것이 없어 흔들림이 문제 되지
# 않으므로 다른 이동(0.15)보다 70 % 빠르게 둔다(2026-12-09 요청).
RETREAT_VELOCITY_SCALING = 0.255

# 쥔 peg 의 흔들림은 **기다리지 않고 한 주기를 평균한다**(2026-12-17). 흔들림은 감쇠하지
# 않아서(멎기를 기다리던 2 s 창 판정은 2026-12-16 에 뺐다) 그 순간 표본 하나로 재면 위상에 따라
# 진폭만큼 틀린다. 2026-12-17 t1 50회(`MMR-Build_261214`, 진입 전 peg 바닥 끝 tcp 기준 x)에서
# 진폭이 **0.16~0.35 mm**(평균 0.27)로 구멍 정렬 기준(0.50 mm × `ALIGN_MARGIN` = 0.20 mm)과
# 같은 크기였고, 표본 하나가 기준 안에 들 확률이 약 절반이라 **9회가 정렬 거부로 실패했다**
# (전부 '0.20~0.34 mm 에서 멈췄다', 보정마다 x 부호가 뒤집혔다). 흔들림은 개폐축(world y)을
# 축으로 한 진자라 바닥 끝이 x 로만 움직이고, 집을 때 peg 이 많이 기울수록(처음 y 가 0 에
# 가까울수록) 크다. 한 주기 평균은 위상과 무관한 **흔들림 중심**을 준다 — 정렬 1회에 약 2 s 가
# 붙는다. 주기는 같은 50회에서 잰 1.85 s(표준편차 0.04 s)다; 창이 주기와 5 % 어긋나도 남는
# 잔차는 진폭의 약 5 % 다. ⚠️ **들어올림 · 이송 속도(`LIFT_VELOCITY_SCALING` ·
# `TRAVERSE_VELOCITY_SCALING`)를 바꾸면 진폭이, 그리퍼 · peg 를 바꾸면 주기가 달라진다** —
# 주기가 바뀌면 이 값을 다시 잰다.
SWING_PERIOD_SEC = 1.85
# 한 주기 안에서 상태를 읽는 간격. scene 이 10 Hz 라 이보다 촘촘해도 같은 표본을 다시 읽는다 —
# 시간에 고르게 읽으면 그래도 평균은 치우치지 않는다.
SWING_SAMPLE_SEC = 0.05

# 개폐축(손가락 둘을 잇는 축)의 방향, base 의 +x 에서 잰 각.
#
# **`grasp_center` 기준이다** — 트윈의 `move_linear` 이 기본으로 그 프레임을 쓰고,
# 그 프레임의 x 축이 곧 개폐축이라 이 값이 그대로 개폐축 각이 된다 (실측 −90.0°).
#
# ⚠️ **`fb_move_peg.py` 의 `DEFAULT_GRASP_YAW = +π/2` 와 부호가 반대인데 같은 자세다.**
# 저쪽은 `panda_link8` 기준으로 만들면서 `yaw − 90°` 를 쓰고 이쪽은 트윈이 `+90°` 를
# 더하므로, 같은 손목 해에 이르는 입력이 180° 어긋난다. 2지 그리퍼는 180° 대칭이라
# **개폐축은 같지만 손목 해가 다르다** — 반대 값을 쓰면 `ready` 에서 출발할 때 joint7 이
# 상한(+2.897)까지 0.5° 로 붙어 **카테시안 계획이 12.5 % 에서 끊긴다.**
GRASP_YAW = -math.pi / 2.0

# ---------------------------------------------------------------- 바로잡기 시연(섭동)
#
# Isaac 쌓기 수집과 같은 D · P · C 를 peg 절차에 끼운다(`perturb.py`, 설계 rdfp_ws
# docs/learning/fb_바로잡기_시연_수집_설계.md). 펑션베이에 따로 두는 것은 **높이 하한**이다.
#
# 집기: 2026-12-18 평가에서 정책이 쥐는 높이 근처에서 수평으로 15~33 mm 빗나갔는데(접근 높이
# 0.12 에서는 8~15 mm), 시연은 모두 peg 중심에 정확히 내려가 쥐어(98/98 이 0.0 mm) 빗나간
# 파지에서 돌아오는 장면이 없었다. 그래서 P 를 **쥐는 높이 바로 위까지** 내린다. 그 높이에서
# 손끝은 고정물 윗면보다 위(쥐는 높이 = 윗면 + 손끝 오프셋 + 10 mm)라 고정물에는 닿지 않고,
# 닿을 수 있는 것은 peg 하나다 — 열린 손가락 사이(개폐축 방향 ±반폭)에 peg 가 남아야 한다.
#
# 쥐는 높이 위 P 높이 하한(`grasp_center`). C 가 이보다 더 내려가지 않는다.
PICK_PERTURB_FLOOR_ABOVE_GRASP = 0.005
# 열린 그리퍼 패드 사이 폭의 절반(m). 2026-12-18 평가 bag 의 `gripper_states.width` 78.5 mm.
GRIPPER_OPEN_HALF_SPAN = 0.039
# 낮은 P 에서 peg 옆면과 패드 사이에 남길 여유(m) — yaw 섭동(최대 6°)이 패드 끝을 약 4 mm 옮긴다.
PICK_PERTURB_FINGER_MARGIN = 0.007
# 손끝이 peg 윗면보다 이만큼 위면 방향 제한을 두지 않는다(m).
PICK_PERTURB_TOP_CLEARANCE = 0.010
# 놓기: 쥔 peg 의 바닥 끝이 고정물 윗면보다 이만큼 위에 남게 P 높이 하한을 둔다(m).
PLACE_PERTURB_BOTTOM_CLEARANCE = 0.010

# 어긋난 쥐기(`perturb.py` 머리말): 마지막 하강을 D(중심 위 이 높이까지, 가리지 않는다) ·
# P(어긋난 쥐는 자리, 가린다) 로 나눈다. D 가 없으면 P 가 접근 높이에서 비스듬히 내려가 가림
# 구간이 길어지고 바른 하강까지 학습에서 빠진다 — 바로잡기의 D 와 같은 이유다(쥐는 높이 위, m).
GRASP_OFFSET_PRE_Z = 0.010

# ---------------------------------------------------------------- 정지 없는 시연(`pause_free`)
#
# 학습용 시연에서는 **다음 동작의 시각을 관측으로 알 수 없는 정지**를 없앤다(2026-12-18).
# 하강 끝에서 정착 판정(약 3 s)을 기다린 뒤 닫고, 닫힌 뒤 `sleep 1.5` 와 측정을 거쳐 들어올리던
# 시연(정지 중앙값 3.23 s · 3.50 s, 148 에피소드)으로 학습한 ACT 정책은 쥐는 높이에서 **닫기를
# 시작하지 못했다** — 정지 중 화면이 같아 "언제"를 알 수 없고, chunk(2 s)보다 긴 정지에서는
# 대부분의 프레임이 "2 s 동안 그대로"를 레이블로 받는다. 시연 프레임에서도 쥐는 순간까지
# `open` 만 냈고, 손가락이 닫힌 것이 보인 뒤에야 `grasp` 를 냈다.
#
# 그래서 `pause_free` 면 ① 마지막 하강 · 섭동 이동이 정착을 기다리지 않고(곧바로 다음 동작),
# ② 쥔 뒤 고정 대기 없이 바로 파지 간격을 재고 들어올린다 — 끊지 않고 빠르게
# (`PAUSE_FREE_LIFT_VELOCITY_SCALING`; 느린 가속이 남긴 "거의 제자리" 구간까지 없앤다). 닫히는 동안(약 1.2 s 램프)은
# 손가락이 움직이므로 정지가 아니다. 놓기에서는 ③ 섭동(C) 뒤 재정렬이 먼저 오프셋만 재서
# 지금 목표로 충분하면 움직이지 않고(예전: 재기 → 0 mm 이동 + 정착 → 재기, 약 7 s),
# ④ 구멍으로 내린 뒤 정착을 기다리지 않고 곧바로 열며, 앉음은 물러난 뒤 놓인 peg 으로 확인한다
# (미착석이면 peg 은 이미 놓였다 — 수집은 그 에피소드를 실패로 남기고 다음 회의 씬 초기화가
# 복구한다). 처음 정렬의 측정(정렬마다 정착 + 흔들림 한 주기)은 트레이 여유(0.50 mm)에 필요해
# 남긴다.


class PegInHoleError(RuntimeError):
    """절차가 **로봇을 움직이기 전에 또는 안전한 상태에서** 멈춘 경우.

    미착석으로 멈춘 경우에는 ``holding`` 이 True 다 — **peg 을 쥔 채**라는 뜻이며,
    놓으면 시뮬레이터가 물체를 씬 밖으로 튕겨낸다.
    """

    def __init__(self, message: str, *, holding: bool = False) -> None:
        super().__init__(message)
        self.holding = holding


# ---------------------------------------------------------------- 기하 헬퍼


def _pose(x: float, y: float, z: float) -> dict:
    return {'position': {'x': float(x), 'y': float(y), 'z': float(z)},
            'orientation': down_with_yaw(GRASP_YAW)}


def tilt_deg(obj: dict) -> float:
    """원기둥 축이 연직에서 벗어난 각(도). 0 이면 서 있다."""
    q = obj['pose']['orientation']
    axis_z = 1.0 - 2.0 * (q['x'] * q['x'] + q['y'] * q['y'])
    return math.degrees(math.acos(min(1.0, abs(axis_z))))


def vertical_half_extent(obj: dict) -> float:
    """물체가 중심에서 위아래로 얼마나 뻗는가 — **자세를 반영한다.**

    ⚠️ `dimensions[0]`(원기둥 길이)을 그냥 수직 크기로 쓰면 **누운 물체에서 틀린다.**
    50 mm peg 이 누우면 수직 크기는 길이가 아니라 지름(16 mm)이다. 그렇게 계산하면
    바닥을 17 mm 낮게 잡아 손끝 목표가 탁자 아래로 내려간다.
    """
    length, radius = obj['dimensions'][0], obj['dimensions'][1]
    q = obj['pose']['orientation']
    axis_z = 1.0 - 2.0 * (q['x'] * q['x'] + q['y'] * q['y'])
    horizontal = max(0.0, 1.0 - axis_z * axis_z) ** 0.5
    return abs(axis_z) * (length / 2.0) + horizontal * radius


def axis_of(obj: dict) -> tuple:
    """원기둥의 **위를 향하는 축 단위벡터**. 쿼터니언의 로컬 z 를 회전시킨 것이다."""
    q = obj['pose']['orientation']
    ax = (2 * (q['x'] * q['z'] + q['y'] * q['w']),
          2 * (q['y'] * q['z'] - q['x'] * q['w']),
          1 - 2 * (q['x'] ** 2 + q['y'] ** 2))
    return ax if ax[2] >= 0 else tuple(-v for v in ax)


def bottom_of(obj: dict) -> tuple:
    """원기둥 **아래쪽 끝면의 중심** `(x, y, z)`.

    ⚠️ **구멍에 들어가는 것은 중심이 아니라 이 점이다.** 기울기가 작아도 지렛대가
    길어서 무시할 수 없다 — 50 mm peg 이 0.74° 기울면 바닥은 중심에서 **0.32 mm**
    벗어나는데, 모따기 없는 트레이의 반경 여유가 **0.50 mm** 뿐이라 그 하나로
    한계에 닿는다 (2026-09-11 실측: 중심으로 맞춰 두 번 연속 입구에 걸렸다).
    """
    p = obj['pose']['position']
    ax = axis_of(obj)
    half = obj['dimensions'][0] / 2.0
    return (p['x'] - half * ax[0], p['y'] - half * ax[1], p['z'] - half * ax[2])


def entry_clearance(fixture: dict, peg_radius: float) -> Optional[float]:
    """입구에서 허용되는 **반경 오차**. 안지름을 모르면 `None`.

    구멍은 입구가 모따기되어 있어 실제로는 더 관대하지만(실측 반경 9.47 mm), **모따기를
    믿고 계산하지 않는다** — 트레이에는 없기 때문이다. 보수적인 쪽을 쓴다.
    """
    inner = fixture.get('inner_diameter')
    return None if inner is None else inner / 2.0 - peg_radius


def covers_xy(fixture: dict, x: float, y: float) -> Optional[bool]:
    """이 고정물이 `(x, y)` 를 덮는가. **발자국을 모르면 `None`** 이다.

    `None` 을 `False` 로 뭉개면 안 된다 — "안 덮는다"와 "모른다"는 다르고, 뒤를
    모르는 채로 손끝을 내리면 그대로 부딪힌다.
    """
    extent = fixture.get('outer_extent_xy')
    if extent is None:
        return None
    center = fixture['position']
    return (abs(x - center['x']) <= extent[0] / 2.0
            and abs(y - center['y']) <= extent[1] / 2.0)


def top_z(fixture: dict) -> Optional[float]:
    """**손끝이 닿는 윗면**의 높이 — 구멍·트레이는 입구면이다. 모르면 `None`."""
    entry = fixture.get('entry_point')
    return None if entry is None else entry['z']


def floor_at(fixtures: dict, x: float, y: float, table_z: float = 0.0) -> tuple:
    """`(x, y)` 에서 **손끝이 닿는 실효 바닥** — `(높이, 근거 이름, 판정불가 목록)`.

    **물체 자체의 바닥으로 판단하면 안 된다** — 구멍에 꽂힌 peg 은 바닥이 구멍 속
    (z=+0.003)이지만 손끝이 실제로 닿는 면은 구멍 상면(z=+0.028)이라, 그대로 내리면
    칼라를 15 mm 파고든다 (2026-09-10 실측).
    """
    floor, source, unknown = float(table_z), None, []
    for name in sorted(fixtures):
        fixture = fixtures[name]
        covered = covers_xy(fixture, x, y)
        if covered is None:
            unknown.append(name)
            continue
        top = top_z(fixture)
        if covered and top is not None and top > floor:
            floor, source = top, name
    return floor, source, unknown


def grasp_height(obj: dict, floor_z: float) -> float:
    """`grasp_center` 를 어디에 둘 것인가.

    **두 조건을 따로 본다.** 손끝이 바닥을 안 치는가, 그리고 패드가 물체를 덮는가.
    파지 중심을 물체 중심에 맞추려 하면 안 된다 — 실제로 잡는 것은 56.5 mm 짜리 패드
    면이라 물체가 그 구간에 들어오기만 하면 된다.
    """
    bottom = max(obj['pose']['position']['z'] - vertical_half_extent(obj), floor_z)
    return bottom + FINGERTIP_OFFSET + FINGERTIP_CLEARANCE


# ---------------------------------------------------------------- 관측


def _read(twin: RobotTwinClient, name: str, *, timeout_sec: float = STALE_TOLERANCE_SEC):
    """상태 변수를 읽는다 — **잠깐 낡은 것은 기다린다.**

    이 시뮬레이터는 **주기적으로 멈춘다** (실측 34초마다 약 2초, 회차에 따라 최대 2.2초).
    그동안 상태가 `STALE` 로 보고되는데, 그때마다 작업을 통째로 중단하면 **긴 작업은
    거의 끝나지 않는다** — 실제로 왕복 반복 중 2회차에서 peg 을 쥔 채 멈췄다
    (2026-09-11).

    **영영 기다리지는 않는다.** `timeout_sec` 을 넘도록 안 돌아오면 그것은 잠깐 멈춘
    것이 아니라 **끊긴 것**이므로 그대로 올린다.
    """
    deadline = time.monotonic() + timeout_sec
    while True:
        body = twin.read_raw(name)
        if body.get('quality') == 'OK':
            return body['value']
        if time.monotonic() >= deadline:
            raise PegInHoleError(
                f"상태 변수 {name!r} 이 {body.get('quality')} 로 {timeout_sec:g}초 넘게 "
                f"머물렀다 ({body.get('reason') or '사유 없음'}) — 잠깐 멈춘 것이 아니라 "
                '끊긴 것이다. 시뮬레이터와 스택을 확인한다', holding=True)
        time.sleep(0.3)


def _read_scene(twin: RobotTwinClient) -> dict:
    objects = _read(twin, 'scene_objects')['objects']
    if OBJECT not in objects:
        raise PegInHoleError(f"scene_objects 에 {OBJECT!r} 이 없다 — scene 노드를 본다")
    return objects[OBJECT]


def _read_fixtures(twin: RobotTwinClient) -> dict:
    return _read(twin, 'fixtures')['fixtures']


def _tcp(twin: RobotTwinClient) -> dict:
    """지금 `grasp_center` 위치. `move_linear` 목표와 **같은 프레임**이다."""
    return _read(twin, 'ee_pose')['pose']['position']


def where_is_peg(twin: RobotTwinClient) -> tuple:
    """peg 이 어느 고정물 위에 있는가 — `(물체, 고정물 목록, 이름 또는 None)`."""
    obj = _read_scene(twin)
    fixtures = _read_fixtures(twin)
    p = obj['pose']['position']
    _, source, _ = floor_at(fixtures, p['x'], p['y'])
    return obj, fixtures, source


def other_fixture(fixtures: dict, source: Optional[str]) -> str:
    """*"다른 자리"* 를 고른다. 후보가 하나가 아니면 **묻는다.**"""
    others = [n for n in sorted(fixtures) if n != source]
    if len(others) != 1:
        raise PegInHoleError(
            f'목적지를 정할 수 없다 — 고정물 {sorted(fixtures)} 중 하나를 지정한다')
    return others[0]


# ---------------------------------------------------------------- 이동


def _go(twin: RobotTwinClient, x: float, y: float, z: float, *, velocity_scaling: float,
        tol_m: float = 0.005, require_reached: bool = True, settle: bool = True) -> dict:
    """`grasp_center` 를 절대 좌표로 옮긴다. **멈출 때까지 기다린 뒤** 판정한다.

    `require_reached` 를 끄는 것은 **접촉이 예상되는 구간뿐**이다 (구멍으로의 하강).
    거기서는 못 간 것 자체가 정보이고, 앉음 확인이 뒤에서 판정한다.

    `settle` 을 끄면 정착을 기다리지 않고 **도달 판정도 하지 않는다** — 개루프라 스트리밍이
    끝난 순간의 값은 아직 움직이는 중이어서 판정 근거가 못 된다. 끄는 것은 **접촉이 없고,
    바로 뒤에 이 이동의 도착 위치를 재지 않는 이동뿐**이다(2026-12-16 요청 — 접근 · 들어올림 ·
    물러남). 펑션베이 `t1` 의 정착 판정은 `quiet_sec` 2.5 s 라 이동마다 약 3 s 가 붙는다.
    """
    check = move_linear_verified(twin, _pose(x, y, z), tol_m=tol_m,
                                 velocity_scaling=velocity_scaling,
                                 settle_sec=SETTLE_SEC if settle else 0.0)
    if check['result'].get('status') != 'COMPLETED':
        raise PegInHoleError(
            f"move_linear 이 실패했다: {check['result'].get('status')} "
            f"({check['result'].get('error') or check['result'].get('detail')})")
    if not settle:
        return check
    if check.get('reason') == 'SETTLE_TIMEOUT' or (require_reached and not check.get('reached')):
        # 접촉 구간의 위치 오차 허용은 정착 확인 실패까지 허용하는 것이 아니다.
        # **여기서 멈추는 것이 중요하다.** 못 간 자리를 도달한 것으로 알고 다음 목표를
        # 만들면 그 오차가 그대로 실린다 — 정렬이 틀어지면 peg 이 입구에서 기운다.
        raise PegInHoleError(
            f'({x:+.4f}, {y:+.4f}, {z:+.4f}) 에 도달하지 못했다 '
            f"(오차 {check.get('error_m', float('nan')) * 1000:.2f} mm, "
            f"{check.get('why', '경로가 잘렸거나 접촉했다')})", holding=True)
    return check


# ---------------------------------------------------------------- 절차


def pick_detour_plan(perturbation: EpisodePerturbation, obj: dict,
                     height: float) -> Optional[StagePlan]:
    """집기 하강의 D · P · C 목표. 섭동하지 않게 뽑혔거나 자리가 없으면 None.

    P 는 접근 높이(`APPROACH_Z`)와 쥐는 높이 + `PICK_PERTURB_FLOOR_ABOVE_GRASP` 사이에 둔다.
    손끝이 peg 윗면 + `PICK_PERTURB_TOP_CLEARANCE` 아래로 내려가는 P 는 개폐축 방향 변위를
    peg 가 열린 패드 사이에 남는 만큼으로 묶는다 — 넘으면 손가락이 peg 위에 얹힌다.
    """
    p = obj['pose']['position']
    final = _pose(p['x'], p['y'], height)
    peg_top = p['z'] + vertical_half_extent(obj)
    radius = obj['dimensions'][1]
    along_limit = GRIPPER_OPEN_HALF_SPAN - radius - PICK_PERTURB_FINGER_MARGIN
    # `grasp_center` 의 x 축이 개폐축이고 그 방위가 `GRASP_YAW` 다.
    cos_a, sin_a = math.cos(GRASP_YAW), math.sin(GRASP_YAW)

    def accept(dx: float, dy: float, z_p: float) -> bool:
        if z_p - FINGERTIP_OFFSET >= peg_top + PICK_PERTURB_TOP_CLEARANCE:
            return True
        return abs(dx * cos_a + dy * sin_a) <= along_limit

    return perturbation.plan('pick', final=final, z_above=APPROACH_Z,
                             floor_z=height + PICK_PERTURB_FLOOR_ABOVE_GRASP, accept=accept)


def place_detour_plan(perturbation: EpisodePerturbation, fixtures: dict, aim_x: float,
                      aim_y: float, travel_z: float, gap: float,
                      half_extent: float) -> Optional[StagePlan]:
    """놓기 하강의 D · P · C 목표 — 정렬을 마친 `(aim_x, aim_y)` 에서 시작한다.

    쥔 peg 의 바닥 끝(`grasp_center + gap − half_extent`)이 가장 높은 고정물 윗면 +
    `PLACE_PERTURB_BOTTOM_CLEARANCE` 위에 남는 높이까지만 내린다 — 그 높이면 변위 방향과
    무관하게 어느 고정물에도 닿지 않는다.
    """
    tops = [t for t in (top_z(f) for f in fixtures.values()) if t is not None]
    floor = max(tops, default=0.0) + PLACE_PERTURB_BOTTOM_CLEARANCE - gap + half_extent
    return perturbation.plan('place', final=_pose(aim_x, aim_y, travel_z), z_above=travel_z,
                             floor_z=floor)


def _masked_move(twin: RobotTwinClient, pose: dict, perturbation: EpisodePerturbation, *,
                 velocity_scaling: float, holding: bool, settle: bool) -> None:
    """가릴 이동(P) 하나 — ``operation_id`` 를 가릴 목록에 넘긴다. 못 얻거나 못 가면 멈춘다."""
    check = move_linear_verified(twin, pose, tol_m=0.005, velocity_scaling=velocity_scaling,
                                 settle_sec=SETTLE_SEC if settle else 0.0)
    outputs = (check.get('result') or {}).get('outputs') or {}
    known = perturbation.mask(outputs.get('operation_id'))
    reached = check.get('reached') if settle else True
    if (check.get('result') or {}).get('status') != 'COMPLETED' or not reached:
        raise PegInHoleError(f"섭동 이동이 도달하지 못했다 ({check.get('why') or check.get('reason')})",
                             holding=holding)
    if not known:
        raise PegInHoleError('섭동 이동의 operation_id 를 얻지 못했다 — 학습 레이블에서 가릴 수 없다',
                             holding=holding)


def _run_offset_grasp_descent(twin: RobotTwinClient, plan: GraspOffsetPlan,
                              perturbation: EpisodePerturbation, *, x: float, y: float,
                              height: float, from_z: float, verbose: bool,
                              settle: bool = True) -> None:
    """어긋난 쥐기의 마지막 하강 — D(중심 위 `height + GRASP_OFFSET_PRE_Z`) → P(어긋난 자리).

    D 는 지금 높이(`from_z`)가 D 높이보다 `min_descent_m` 넘게 높을 때만 넣는다 — 바로잡기(C)가
    이미 그 아래까지 내려왔으면 올라가지 않고 P 가 바로 간다. P 의 높이는 `height − low` 다
    (손끝 여유 `FINGERTIP_CLEARANCE` 10 mm 에서 `low` 상한 5 mm 를 빼도 고정물 윗면 위다).
    """
    dx, dy = plan.offset_m
    if verbose:
        print(f'  어긋난 쥐기: d ({dx * 1000:+.1f}, {dy * 1000:+.1f}) mm, '
              f'{plan.low_m * 1000:.1f} mm 낮게')
    pre = height + GRASP_OFFSET_PRE_Z
    if from_z - pre >= perturbation.config.min_descent_m:
        _go(twin, x, y, pre, velocity_scaling=0.25, settle=settle)
    perturbation.in_detour = True
    _masked_move(twin, _pose(x + dx, y + dy, height - plan.low_m), perturbation,
                 velocity_scaling=0.25, holding=False, settle=settle)
    perturbation.in_detour = False


def _run_detour(twin: RobotTwinClient, plan: StagePlan, perturbation: EpisodePerturbation, *,
                velocity_scaling: float, holding: bool, verbose: bool,
                settle: bool = True) -> None:
    """D(가리지 않는 하강) → P(가릴 섭동) → C(바로잡기)를 차례로 한다.

    P 의 ``operation_id`` 를 가릴 목록에 넘긴다. **못 얻으면 멈춘다** — 가릴 연산을 지목할 수
    없는 에피소드는 섭동 동작이 그대로 학습되므로 데이터로 쓸 수 없다. P · C 도중 예외로 빠져나가면
    ``in_detour`` 가 True 로 남아 기록이 미완(export 가 그 에피소드를 뺀다)이 된다.

    ``settle`` 을 끄면(정지 없는 시연) 세 이동 모두 정착을 기다리지 않고 도달 판정도 하지 않는다 —
    P 는 연산이 `COMPLETED` 인지만 본다. 목표가 모두 절대 좌표라 다음 이동이 앞의 잔차를 잇지 않는다.
    """
    if verbose:
        rec = plan.record()
        print(f"  섭동 {plan.stage}: d {rec['d_mm']} mm, yaw {rec['yaw_deg']:+.1f}°, "
              f"z_p {plan.z_p:.4f} → z_c {plan.z_c:.4f}")
    if plan.d_pose is not None:
        d = plan.d_pose['position']
        _go(twin, d['x'], d['y'], d['z'], velocity_scaling=velocity_scaling, settle=settle)

    perturbation.in_detour = True
    _masked_move(twin, plan.p_pose, perturbation, velocity_scaling=velocity_scaling,
                 holding=holding, settle=settle)

    c = plan.c_pose['position']
    _go(twin, c['x'], c['y'], c['z'], velocity_scaling=velocity_scaling, settle=settle)
    perturbation.in_detour = False


def pick_peg(twin: RobotTwinClient, *, verbose: bool = True,
             perturbation: Optional[EpisodePerturbation] = None,
             pause_free: bool = False) -> float:
    """peg 을 집는다. **파지 간격 `peg − grasp_center`** 를 돌려준다.

    그 간격이 뒤따르는 두 판정의 입력이다 — 기하 확인과 앉음 확인 모두 이 값을 쓴다.

    `perturbation` 을 주면 접근과 하강 사이에 D · P · C 를 끼운다(`pick_detour_plan`). 어긋난 쥐기가
    뽑혔으면 마지막 하강을 D · P 로 바꿔 peg 중심에서 비킨 자리에서 쥔다(`_run_offset_grasp_descent`).

    `pause_free` 면 마지막 하강 · 섭동 이동의 정착을 기다리지 않고 곧바로 닫으며, 쥔 뒤 고정
    대기를 두지 않는다(머리말 "정지 없는 시연"). 접근 오차는 정착 전 값이라 출력하지 않는다.
    """
    obj, fixtures, source = where_is_peg(twin)
    tilt = tilt_deg(obj)
    if tilt > UPRIGHT_LIMIT_DEG:
        raise PegInHoleError(
            f'peg 이 {tilt:.1f}° 기울어져 있다 — 서 있는 물체만 다룬다')

    p = obj['pose']['position']
    floor, name, unknown = floor_at(fixtures, p['x'], p['y'])
    if unknown:
        # 발자국을 모르는 고정물이 있으면 바닥이 **낙관적일 수 있다.**
        print(f'  ⚠️ 발자국을 몰라 판정 못한 고정물: {unknown} — 바닥이 낙관적일 수 있다')
    height = grasp_height(obj, floor)
    if verbose:
        print(f'  출발 {name or "탁자"} (실효 바닥 {floor:+.4f}) → grasp_center {height:.4f}')

    set_gripper(twin, 'open')
    # 접근은 접촉이 없고 다음 하강이 절대 목표라 정착을 기다리지 않는다.
    _go(twin, p['x'], p['y'], APPROACH_Z, velocity_scaling=0.15, settle=False)
    plan = pick_detour_plan(perturbation, obj, height) if perturbation is not None else None
    if plan is not None:
        _run_detour(twin, plan, perturbation, velocity_scaling=0.25, holding=False,
                    verbose=verbose, settle=not pause_free)
    offset = perturbation.grasp_offset() if perturbation is not None else None
    if offset is None:
        _go(twin, p['x'], p['y'], height, velocity_scaling=0.25, settle=not pause_free)
    else:
        _run_offset_grasp_descent(twin, offset, perturbation, x=p['x'], y=p['y'], height=height,
                                  from_z=plan.z_c if plan is not None else APPROACH_Z,
                                  verbose=verbose, settle=not pause_free)

    if not pause_free:
        tcp = _tcp(twin)
        error = math.hypot(tcp['x'] - p['x'], tcp['y'] - p['y'])
        if verbose:
            print(f'  접근 오차 수평 {error * 1000:.2f} mm  z {(tcp["z"] - height) * 1000:+.2f} mm')

    result = set_gripper(twin, 'grasp')
    if not result.get('at_goal'):
        raise PegInHoleError(f'파지가 성립하지 않았다 — at_goal={result.get("at_goal")}, '
                             f'stalled={result.get("stalled")}')
    if not pause_free:
        time.sleep(1.5)

    held = _read_scene(twin)
    gap = held['pose']['position']['z'] - _tcp(twin)['z']
    tilt = tilt_deg(held)
    if verbose:
        print(f'  파지 간격 {gap * 1000:+.2f} mm (정상 약 −54), 기울기 {tilt:.2f}°')
    if tilt > UPRIGHT_LIMIT_DEG:
        raise PegInHoleError(
            f'집은 뒤 peg 이 {tilt:.1f}° 기울었다 — 이대로는 구멍 입구에서 걸린다',
            holding=True)
    return gap


def check_geometry(fixture: dict, gap: float, half_extent: float, *,
                   verbose: bool = True) -> float:
    """완전 삽입이 기하적으로 가능한가. 목표 `grasp_center` z 를 돌려준다.

    `half_extent` 는 **peg 의 수직 반높이**다 (고정물 깊이의 절반이 아니다). 완전히
    꽂히면 peg 바닥이 구멍 바닥에 닿으므로 peg 중심은 `바닥 + 반높이` 에 오고, 거기서
    파지 간격만큼 빼면 `grasp_center` 목표가 된다.

    Raises:
        PegInHoleError: 손끝이 고정물 상면 아래로 들어가야 할 때. peg 이 그리퍼 안에서
            밀려 올라간 것이며, **그대로 밀어 넣으면 물체가 튕겨 나간다.** 아직 움직이기
            전이므로 `holding` 은 True 다 — 쥔 채로 서 있다.
    """
    floor_point = fixture.get('floor_point')
    if floor_point is None:
        raise PegInHoleError(
            f"{fixture['name']} 은 바닥 높이를 모른다 (floor_point 가 없다) — "
            '꽂을 수 없다. 안쪽 형상을 재야 한다', holding=True)
    target = floor_point['z'] + half_extent - gap
    tip = target - FINGERTIP_OFFSET
    top = top_z(fixture)
    if verbose:
        print(f'  간격 {gap * 1000:+.2f} mm → 완전 삽입 시 grasp_center {target:.4f}, '
              f'손끝 {tip:+.4f}')
        print(f'  {fixture["name"]} 상면 {top:+.4f} → 여유 {(tip - top) * 1000:+.1f} mm')
    if top is not None and tip <= top:
        raise PegInHoleError(
            f'손끝이 {fixture["name"]} 상면 아래로 들어가야 완전 삽입이 된다 — 불가능하다.\n'
            f'  peg 이 그리퍼 안에서 밀려 올라갔다 (간격 {gap * 1000:+.1f} mm, 정상 약 −54).\n'
            f'  놓았다 다시 잡은 뒤 재시도한다.', holding=True)
    return target


def _is_seated(peg: dict, entry: dict) -> bool:
    """peg 중심이 `entry` 의 높이와 수평 자리에 **둘 다** 있는가."""
    return (abs(peg['z'] - entry['z']) < SEAT_TOL
            and math.hypot(peg['x'] - entry['x'], peg['y'] - entry['y']) <= SEAT_LATERAL_TOL)


def _measure_held(twin: RobotTwinClient) -> dict:
    """쥔 peg 의 바닥 끝을 **흔들림 한 주기(`SWING_PERIOD_SEC`) 평균**으로 잰다.

    돌려주는 것: `bottom` (바닥 끝 x, y 평균), `offset` (바닥 끝 − tcp 의 x, y 평균),
    `swing` (바닥 끝 x 의 반폭 — 흔들림 진폭의 근사), `tilt` (기울기 평균), `obj` (마지막 표본).

    바닥과 tcp 를 **같은 순간에 짝지어** 읽는다 — 팔이 정착 중에 조금 움직여도 오프셋은
    그대로이기 때문이다.
    """
    bottoms = []
    offsets = []
    tilts = []
    obj = None
    end = time.monotonic() + SWING_PERIOD_SEC
    while True:
        obj = _read_scene(twin)
        tcp = _tcp(twin)
        bottom = bottom_of(obj)
        bottoms.append((bottom[0], bottom[1]))
        offsets.append((bottom[0] - tcp['x'], bottom[1] - tcp['y']))
        tilts.append(tilt_deg(obj))
        if time.monotonic() >= end:
            break
        time.sleep(SWING_SAMPLE_SEC)
    n = len(bottoms)
    xs = [b[0] for b in bottoms]
    return {'bottom': (sum(xs) / n, sum(b[1] for b in bottoms) / n),
            'offset': (sum(o[0] for o in offsets) / n, sum(o[1] for o in offsets) / n),
            'swing': (max(xs) - min(xs)) / 2.0,
            'tilt': sum(tilts) / n,
            'samples': n,
            'obj': obj}


def _align_bottom_over(twin: RobotTwinClient, entry: dict, clearance: Optional[float], *,
                       travel_z: float, verbose: bool = True,
                       aim: Optional[tuple] = None) -> tuple:
    """peg **바닥 끝**을 `entry` 위에 올린다. `(목표 x, 목표 y, 남은 오차)`.

    한 번에 안 맞는다 — 옆으로 100 mm 옮기면 peg 이 그리퍼 안에서 조금 돌아앉아서,
    옮기기 **전에** 잰 오프셋으로 계산한 목표는 0.4 mm 쯤 빗나간다. 모따기가 있는
    구멍은 그 정도를 삼키지만(여유 1.47 mm) **모따기가 없는 트레이는 0.50 mm 뿐이라
    그대로 입구에 걸린다** (2026-09-11: 같은 정렬 품질에서 구멍 성공·트레이 실패).

    그래서 **재고 고치기를 반복한다.** 매번 바닥 끝을 흔들림 한 주기 평균으로 재고
    (`_measure_held`), 그 중심이 입구에 오도록 목표를 옮긴다. 줄지 않으면 더 흔들지 않고
    그대로 돌려준다 — 호출자가 여유와 대조해 판정한다.

    `aim` 은 팔이 이미 향하고 있는 목표 `(x, y)` 다(섭동 C 뒤). 주면 먼저 오프셋만 재서 그 목표가
    만들 바닥 오차(`aim + 오프셋 − 입구`)가 여유 안이면 **움직이지 않고** 돌려준다. 오프셋은
    바닥과 tcp 를 같은 순간에 짝지어 재므로 팔이 아직 정착 중이어도 쓸 수 있다.
    """
    aim_x = aim_y = 0.0
    error = float('inf')
    held = _measure_held(twin)
    if aim is not None and clearance is not None:
        predicted = math.hypot(aim[0] + held['offset'][0] - entry['x'],
                               aim[1] + held['offset'][1] - entry['y'])
        if verbose:
            print(f'  재정렬 확인  지금 목표의 peg 바닥 오차 {predicted * 1000:.2f} mm '
                  f'(흔들림 ±{held["swing"] * 1000:.2f} mm, {held["samples"]}표본 평균)')
        if predicted < clearance * ALIGN_MARGIN:
            return aim[0], aim[1], predicted
    for attempt in range(ALIGN_PASSES):
        # 되먹임: 바닥 끝 − tcp 오프셋의 평균만큼 tcp 를 입구에서 비켜 놓는다.
        aim_x = entry['x'] - held['offset'][0]
        aim_y = entry['y'] - held['offset'][1]
        _go(twin, aim_x, aim_y, travel_z, velocity_scaling=TRAVERSE_VELOCITY_SCALING)

        held = _measure_held(twin)
        dx = held['bottom'][0] - entry['x']
        dy = held['bottom'][1] - entry['y']
        moved = math.hypot(dx, dy)
        if verbose:
            print(f'  정렬 {attempt + 1}회  peg 바닥 오차 ({dx * 1000:+.2f}, {dy * 1000:+.2f}) mm '
                  f'= {moved * 1000:.2f} mm, 흔들림 ±{held["swing"] * 1000:.2f} mm, '
                  f'기울기 {held["tilt"]:.2f}° ({held["samples"]}표본 평균)')
        if moved >= error:
            # 더 안 줄어든다. 흔들수록 peg 이 돌아앉으므로 여기서 멈춘다.
            if verbose:
                print('  → 더 줄지 않는다. 반복을 멈춘다')
            return aim_x, aim_y, min(error, moved)
        error = moved
        if clearance is not None and error < clearance * ALIGN_MARGIN:
            return aim_x, aim_y, error
    return aim_x, aim_y, error


def place_peg(twin: RobotTwinClient, destination: str, gap: float, *,
              travel_z: float = TRAVEL_Z, verbose: bool = True,
              perturbation: Optional[EpisodePerturbation] = None,
              pause_free: bool = False) -> dict:
    """쥐고 있는 peg 을 `destination` 에 꽂는다.

    `perturbation` 을 주면 정렬을 마친 뒤 D · P · C 를 끼우고, C 높이에서 **다시 정렬한다** —
    바로잡기(C)만으로는 트레이 여유(0.50 mm) 안에 못 들어온다(흔들림 진폭이 0.16~0.35 mm).

    **앉음 확인 전에는 놓지 않는다.** 미착석이면 쥔 채로 `PegInHoleError(holding=True)`
    를 던진다 — 놓으면 시뮬레이터가 물체를 씬 밖으로 튕겨내고 복구가 재시작뿐이다.
    **`pause_free` 는 예외다** — 정착을 기다리지 않고 놓고 물러난 뒤 확인한다(머리말 ④).
    """
    fixtures = _read_fixtures(twin)
    if destination not in fixtures:
        raise PegInHoleError(f'{destination!r} 라는 고정물이 없다 — '
                             f'있는 것: {sorted(fixtures)}', holding=True)
    fixture = fixtures[destination]
    entry = fixture['entry_point']

    # **peg 의 반높이**를 쓴다 — 고정물 깊이가 아니다. 누운 물체에서 둘은 크게 다르다.
    half_extent = vertical_half_extent(_read_scene(twin))
    target_z = check_geometry(fixture, gap, half_extent, verbose=verbose)

    tcp = _tcp(twin)
    # 정지 없는 시연은 끊지 않고 빠르게 올린다 — 중간에 "거의 제자리" 구간이 남지 않게.
    lift_scaling = PAUSE_FREE_LIFT_VELOCITY_SCALING if pause_free else LIFT_VELOCITY_SCALING
    # 들어올림은 정착을 기다리지 않는다 — 곧이은 정렬은 tcp 와 peg 바닥의 **상대** 위치로 목표를
    # 만들고, 정렬 이동은 정착을 기다린 뒤 다시 재므로 아직 움직이는 중에 읽은 값이 남지 않는다.
    _go(twin, tcp['x'], tcp['y'], travel_z, velocity_scaling=lift_scaling, settle=False)

    # 멎기는 여기서 기다리지 않는다 — 곧이은 정렬이 재기 전에 기다린다(두 번 기다리면
    # 그만큼 서 있는다). 여기서는 치수만 읽는다.
    held = _read_scene(twin)
    clearance = entry_clearance(fixture, held['dimensions'][1])
    if verbose and clearance is not None:
        print(f'  {destination} 반경 여유 {clearance * 1000:.2f} mm '
              '(모따기는 계산에 넣지 않는다 — 트레이에는 없다)')

    aim_x, aim_y, error = _align_bottom_over(twin, entry, clearance,
                                             travel_z=travel_z, verbose=verbose)
    plan = None
    if perturbation is not None:
        plan = place_detour_plan(perturbation, fixtures, aim_x, aim_y, travel_z, gap,
                                 half_extent)
    if plan is not None:
        # C 뒤의 재정렬이 정착을 기다린 뒤 재므로, `pause_free` 면 D · P · C 는 정착을 기다리지 않는다.
        _run_detour(twin, plan, perturbation, velocity_scaling=TRAVERSE_VELOCITY_SCALING,
                    holding=True, verbose=verbose, settle=not pause_free)
        aim_x, aim_y, error = _align_bottom_over(
            twin, entry, clearance, travel_z=plan.z_c, verbose=verbose,
            aim=(aim_x, aim_y) if pause_free else None)
    if clearance is not None and error >= clearance * ALIGN_MARGIN:
        raise PegInHoleError(
            f'정렬이 {error * 1000:.2f} mm 에서 멈췄다 — {destination} 의 여유 '
            f'{clearance * 1000:.2f} mm 의 {ALIGN_MARGIN:.0%} 안으로 못 들어왔다. '
            '이대로 내리면 입구에 걸린다', holding=True)
    tilt = tilt_deg(_read_scene(twin))
    if tilt > UPRIGHT_LIMIT_DEG:
        # **내려가기 전에 막는다** — 기운 채 내리면 입구에서 걸려 더 기운다.
        raise PegInHoleError(
            f'이송 중 peg 이 {tilt:.1f}° 기울었다 — 내리지 않는다', holding=True)

    began = time.time()
    _go(twin, aim_x, aim_y, target_z, velocity_scaling=0.08, require_reached=False,
        settle=not pause_free)
    if pause_free:
        return _release_then_check(twin, destination, entry, aim_x, aim_y, verbose=verbose)
    peg, tcp = _read_scene(twin)['pose']['position'], _tcp(twin)
    ride = (peg['z'] - tcp['z']) - gap
    if verbose:
        print(f'  하강 {time.time() - began:.1f}s  grasp_center {tcp["z"]:+.4f} '
              f'(오차 {(tcp["z"] - target_z) * 1000:+.2f} mm)  밀림 {ride * 1000:+.2f} mm')

    seated = _is_seated(peg, entry) and ride <= RIDE_LIMIT
    if verbose:
        print(f'  앉음 확인 peg z={peg["z"]:+.4f} (목표 {entry["z"]:.4f} '
              f'± {SEAT_TOL * 1000:.0f} mm), 밀림 {ride * 1000:+.2f} mm → '
              f'{"앉음" if seated else "**미착석**"}')
    if not seated:
        raise PegInHoleError(
            f'peg 이 {destination} 에 앉지 않았다 '
            f'(z={peg["z"]:+.4f}, 목표 {entry["z"]:.4f}, 수평 '
            f'{math.hypot(peg["x"] - entry["x"], peg["y"] - entry["y"]) * 1000:.1f} mm, '
            f'밀림 {ride * 1000:+.2f} mm).\n'
            '  **쥔 채로 둔다** — 놓으면 시뮬레이터가 물체를 씬 밖으로 튕겨낸다 '
            '(복구는 재시작뿐).', holding=True)

    set_gripper(twin, 'open')
    # 놓은 peg 이 자리 잡을 시간. 고정 대기다(2026-12-16 요청: 2.5 → 1.0 s).
    time.sleep(1.0)
    # 물러남은 빈 그리퍼라 접촉이 없고, 뒤의 삽입 오차는 놓인 peg 을 잰다.
    _go(twin, aim_x, aim_y, APPROACH_Z, velocity_scaling=RETREAT_VELOCITY_SCALING, settle=False)

    peg = _read_scene(twin)['pose']['position']
    error = {'x': peg['x'] - entry['x'], 'y': peg['y'] - entry['y'],
             'z': peg['z'] - entry['z']}
    if verbose:
        print(f'  삽입 오차 ({error["x"] * 1000:+.2f}, {error["y"] * 1000:+.2f}, '
              f'{error["z"] * 1000:+.2f}) mm')
    return {'destination': destination, 'seated': True, 'error_m': error}


def _release_then_check(twin: RobotTwinClient, destination: str, entry: dict,
                        aim_x: float, aim_y: float, *, verbose: bool) -> dict:
    """정지 없는 놓기 — 하강이 끝나면 곧바로 열고 물러난 뒤, 놓인 peg 으로 앉음을 확인한다.

    미착석이면 `PegInHoleError(holding=False)` 다 — peg 은 이미 놓였다.
    """
    set_gripper(twin, 'open')
    _go(twin, aim_x, aim_y, APPROACH_Z, velocity_scaling=RETREAT_VELOCITY_SCALING, settle=False)
    peg = _read_scene(twin)['pose']['position']
    error = {'x': peg['x'] - entry['x'], 'y': peg['y'] - entry['y'],
             'z': peg['z'] - entry['z']}
    seated = _is_seated(peg, entry)
    if verbose:
        print(f'  앉음 확인(놓은 뒤) peg z={peg["z"]:+.4f} (목표 {entry["z"]:.4f} '
              f'± {SEAT_TOL * 1000:.0f} mm) → {"앉음" if seated else "**미착석**"}')
        print(f'  삽입 오차 ({error["x"] * 1000:+.2f}, {error["y"] * 1000:+.2f}, '
              f'{error["z"] * 1000:+.2f}) mm')
    if not seated:
        raise PegInHoleError(
            f'peg 이 {destination} 에 앉지 않았다 (z={peg["z"]:+.4f}, 목표 {entry["z"]:.4f}, '
            f'수평 {math.hypot(error["x"], error["y"]) * 1000:.1f} mm) — '
            '정지 없는 시연이라 확인 전에 놓았다', holding=False)
    return {'destination': destination, 'seated': True, 'error_m': error}


def move_peg(twin: RobotTwinClient, destination: Optional[str] = None, *,
             go_home: bool = True, verbose: bool = True,
             perturbation: Optional[EpisodePerturbation] = None,
             pause_free: bool = False) -> dict:
    """peg 을 집어 `destination` 에 꽂는다. 생략하면 **반대쪽**이다.

    `perturbation` 은 바로잡기 시연 수집(`collect_peg --perturb-prob`)이 넘긴다. `pause_free` 는
    학습용 수집이 켠다(머리말 "정지 없는 시연").
    """
    obj, fixtures, source = where_is_peg(twin)
    if destination is None:
        destination = other_fixture(fixtures, source)
    # **이름을 로봇을 건드리기 전에 검증한다.** 안 그러면 오타 하나에 집기까지 하고
    # 나서 거부하게 되어, 헛동작을 하고 peg 을 쥔 채로 멈춘다 (2026-09-11 실측).
    if destination not in fixtures:
        raise PegInHoleError(f'{destination!r} 라는 고정물이 없다 — '
                             f'있는 것: {sorted(fixtures)}')
    if destination == source:
        raise PegInHoleError(f'peg 이 이미 {destination} 에 있다')
    if verbose:
        p = obj['pose']['position']
        print(f'peg ({p["x"]:+.4f}, {p["y"]:+.4f}, {p["z"]:+.4f}) '
              f'{source or "탁자"} → {destination}')

    if go_home:
        set_gripper(twin, 'open')
        move_to_named_target_verified(twin, 'ready')

    if verbose:
        print('\n=== 집기 ===')
    gap = pick_peg(twin, verbose=verbose, perturbation=perturbation, pause_free=pause_free)

    if verbose:
        print(f'\n=== 꽂기 → {destination} ===')
    result = place_peg(twin, destination, gap, verbose=verbose, perturbation=perturbation,
                       pause_free=pause_free)
    result['source'] = source

    if go_home:
        move_to_named_target_verified(twin, 'ready')
    return result


# ---------------------------------------------------------------- CLI


def main(argv: Optional[list] = None) -> int:
    parser = argparse.ArgumentParser(description='peg 을 다른 고정물로 옮겨 꽂는다')
    parser.add_argument('destination', nargs='?', default=None,
                        help='목적지 고정물 이름. 생략하면 반대쪽')
    parser.add_argument('--url', default=DEFAULT_BASE_URL,
                        help='트윈 서버 루트 URL (http(s)://호스트[:포트])')
    parser.add_argument('--twin', default='rdfp01', help='펑션베이 트윈의 id')
    parser.add_argument('--dry-run', action='store_true',
                        help='판단만 하고 움직이지 않는다')
    parser.add_argument('--no-home', action='store_true',
                        help='시작·끝의 ready 복귀를 생략한다')
    args = parser.parse_args(argv)

    twin = RobotTwinClient(base_url=args.url, twin_id=args.twin, agent='robot-twin-peg')
    # 고정물은 펑션베이 트윈만 낸다. id 는 설정에서 바꿀 수 있어 환경 판정의 근거가 못 되므로
    # **능력(`fixtures` 변수)으로** 확인한다 — MCP 의 peg 도구와 같은 기준이다.
    meta = twin.meta()
    if 'fixtures' not in meta.get('variables', []):
        print(f"이 트윈은 고정물(`fixtures` 변수)을 내지 않는다 (backend: {meta.get('backend')}) — "
              '펑션베이 트윈이 필요하다: ./scripts/run_robot_twin.sh --backend panda_functionbay')
        return 1
    try:
        obj, fixtures, source = where_is_peg(twin)
        destination = args.destination or other_fixture(fixtures, source)
        p = obj['pose']['position']
        print(f'peg ({p["x"]:+.4f}, {p["y"]:+.4f}, {p["z"]:+.4f}) '
              f'기울기 {tilt_deg(obj):.1f}°  {source or "탁자"} → {destination}')
        if args.dry_run:
            print('--dry-run — 움직이지 않는다')
            return 0
        result = move_peg(twin, destination, go_home=not args.no_home)
    except PegInHoleError as exc:
        print(f'\n실패: {exc}')
        if exc.holding:
            print('  ⚠️ peg 을 **쥔 채로** 멈췄다. 놓기 전에 원인을 해결한다.')
        return 1
    except OperationFailed as exc:
        print(f'\n연산 실패: {exc}')
        return 1

    e: Any = result['error_m']
    print(f"\n완료 — {result['source']} → {result['destination']}, "
          f"삽입 오차 ({e['x'] * 1000:+.2f}, {e['y'] * 1000:+.2f}, {e['z'] * 1000:+.2f}) mm")
    return 0


__all__ = ['PegInHoleError', 'axis_of', 'bottom_of', 'check_geometry', 'covers_xy',
           'down_with_yaw', 'entry_clearance', 'floor_at',
           'grasp_height', 'main', 'move_peg', 'other_fixture', 'pick_peg', 'place_peg',
           'tilt_deg', 'top_z', 'vertical_half_extent', 'where_is_peg']
