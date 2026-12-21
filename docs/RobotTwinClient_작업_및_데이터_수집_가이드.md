# RobotTwinClient 작업 및 데이터 수집 가이드

> **대상 패키지:** `robot-twin-client 0.1.0` (Python 3.10+)

이 문서는 `robot-twin-client`의 **Layer 3(작업 모듈)**과 **Layer 4(데이터 수집 모듈)**를 다룬다. 장면 초기화, 물체 집기·놓기·쌓기, peg 삽입의 실행 방법과 결과 판정 기준, 그리고 쌓기 작업을 학습 데이터 에피소드로 수집하는 절차를 설명한다.

| 관련 문서 | 다루는 내용 |
|---|---|
| [RobotTwinClient 가이드](RobotTwinClient_가이드.md) | Layer 1·2: HTTP 접속, 상태 조회·연산 호출, 예외, 정착 판정, 좌표 변환 |
| **이 문서** | Layer 3·4: 작업별 선행 조건, Python API · CLI 실행, 결과 판정, 데이터 수집 |
| [로봇 트윈 MCP 서버 설계 및 운영 가이드](로봇_트윈_MCP_서버_설계_및_운영_가이드.md) | 에이전트 연결, MCP 도구 노출 및 호출 결과 계약 |
| [로봇 트윈 사용자 가이드](../../../ros/rdfp_ws/docs/twin/로봇_트윈_사용자_가이드.md) | 트윈 서버 기동, REST API 규약, 백엔드별 설정 및 운영 제약 |

## 목차

| 장 | 내용 | 권장 독자 |
|---|---|---|
| [1. 개요 및 작업 선택](#1-개요-및-작업-선택) | 계층 구조, 모듈별 역할, 백엔드별 좌표 기준 | 모든 사용자 |
| [2. 설치 및 사전 확인](#2-설치-및-사전-확인) | 패키지 설치, 트윈 접속 정보, CLI 사전 검사 | 처음 사용하는 사용자 |
| [3. 장면 초기화 (`scene_reset`)](#3-장면-초기화-scene_reset) | 레시피 목록 조회, 배치 초기화, 갱신 대기 | 모든 사용자 |
| [4. 집기와 놓기 (`pick_n_place`)](#4-집기와-놓기-pick_n_place) | 기본 함수, 그리퍼 판정, CLI · Python 조합 예제 | 작업 개발자 |
| [5. 물체 쌓기 (`stack`)](#5-물체-쌓기-stack) | 파지 오프셋 보정, 쌓기 판정, 반복 평가 | Isaac 작업 사용자 |
| [6. Peg 삽입 (`peg_in_hole`)](#6-peg-삽입-peg_in_hole) | 기하·정렬·착석 판정, 절차 중단 처리 | FunctionBay 작업 사용자 |
| [7. 학습 데이터 수집 (`collect`)](#7-학습-데이터-수집-collect) | 수집 시스템 구성, 에피소드 경계, 결과·종료 코드 | 데이터 수집 담당자 |
| [8. CLI 레퍼런스](#8-cli-레퍼런스) | 콘솔 명령 5종의 접속 기본값, 옵션, 종료 코드 | CLI 사용자 |
| [9. 문제 해결](#9-문제-해결) | 증상별 원인 및 조치 | 모든 사용자 |
| [10. 테스트 및 참고 자료](#10-테스트-및-참고-자료) | 단위 테스트 실행, 관련 코드 및 문서 | 개발자 |

---

## 1. 개요 및 작업 선택

### 1.1 계층 구조

`robot-twin-client`의 모든 작업·수집 모듈은 로봇 트윈을 HTTP/JSON으로 호출하므로 클라이언트 환경에 ROS 2를 설치할 필요가 없다. 이동·그리퍼 명령에는 기반 계층(Layer 1·2)의 헬퍼를 사용하되, **작업 성공 판정**(물체 적재 확인, peg 착석 확인 등)은 각 작업 모듈이 추가로 수행한다.

```mermaid
flowchart TB
    subgraph Client["robot-twin-client (ROS 비의존, Python)"]
        L4["Layer 4: 데이터 수집<br/>collect (세션·에피소드 경계)"]
        L3["Layer 3: 작업 모듈<br/>scene_reset · pick_n_place · stack · peg_in_hole"]
        L12["Layer 1·2: 기반 계층<br/>client · ops · geometry · panda_hand"]
        L4 --> L3
        L3 --> L12
    end
    L12 <-->|HTTP / JSON| Twin["robot_twin (REST 게이트웨이)"]
    Twin <-->|토픽·서비스·액션| Control["robot_control / MoveIt<br/>(Isaac Sim · FunctionBay · mock)"]
    Twin <-->|세션 경계 서비스| Collect["rdfp 수집 계층<br/>(session_control · 레코더 · rosbag)"]
```

### 1.2 모듈별 역할

| 모듈 | CLI 진입점 | 목적 | 대상 환경 및 선행 조건 | 세션·에피소드 생성 |
|---|---|---|---|:-:|
| `scene_reset` | `robot-twin-reset` | 레시피 목록 조회 및 물체 재배치 | `reset_scene` 제공 환경(Isaac · mock) | 없음 |
| `pick_n_place` | `robot-twin-pick` | 물체 집기, 회전 이송, 놓기 | Panda Hand 설정(Isaac · mock), 물체 배치 정보 | 없음 |
| `stack` | `robot-twin-stack` | 물체를 다른 물체 위에 쌓기 및 반복 평가 | Isaac, `scene_objects`와 물체 치수 | 없음 |
| `peg_in_hole` | `robot-twin-peg` | peg을 다른 고정물로 이동·삽입 | FunctionBay 씬, `fixtures`·`scene_objects`·`ee_pose` | 없음 |
| `collect` | `robot-twin-collect` | 쌓기 작업을 세션·에피소드 경계로 감싸 수집 | Isaac + 트윈 + 수집 계층 + rosbag 녹화 프로세스 | 있음 |

### 1.3 작업별 좌표 기준과 프레임 보정

작업 모듈은 대상 백엔드의 엔드이펙터 프레임 규약에 따라 목표 좌표를 다르게 생성한다.

| 구분 | `pick_n_place` · `stack` (Isaac · mock) | `peg_in_hole` (FunctionBay) |
|---|---|---|
| 작업 모듈의 목표 기준 | 손끝 중심(TCP) | 두 패드 사이의 파지 중심(`grasp_center`) |
| 팔 명령 변환 | `panda_hand.to_arm_command()`로 `panda_link8` 명령으로 변환 | 변환 없이 `grasp_center` 좌표를 트윈에 직접 전달 |
| 주의 사항 | FunctionBay 트윈에 직접 호출하면 이중 보정으로 목표가 **약 10 cm 아래**로 어긋나고 손목이 45° 회전한다 | `grasp_center`는 실제 손끝보다 44 mm 위에 있으므로 손끝 여유를 별도로 계산한다 |

> **참고:** 기하 헬퍼의 정식 import 경로는 `robot_twin_client.geometry`, Panda Hand 보정은 `robot_twin_client.panda_hand`다. `pick_n_place`에서 재수출하는 이름은 하위 호환용이다.

---

## 2. 설치 및 사전 확인

### 2.1 패키지 설치

Python 3.10 이상과 `uv`를 사용한다. 프로젝트 루트에서 목적에 맞는 명령으로 가상환경을 구성한다.

```bash
# 작업 CLI 및 라이브러리만 사용하는 환경
uv sync

# 같은 환경에서 MCP 서버도 함께 사용하는 환경
uv sync --extra mcp
```

기본 `uv sync`는 선택되지 않은 선택 의존성(`mcp`)을 제거할 수 있으므로, MCP를 함께 사용하는 환경에서는 이후 동기화에도 `--extra mcp`를 유지한다.

### 2.2 기본 제공 트윈 접속 정보

기본 제공 트윈은 모두 같은 HTTP 포트(`8801`)를 사용하므로 동시에 실행하지 않는다. 환경 판정은 트윈 ID가 아니라 트윈 메타데이터(`twin.meta()['backend']`)를 기준으로 한다.

| 환경 | 기본 URL | 기본 트윈 ID | `backend` 값 |
|---|---|---|---|
| Isaac Sim | `http://127.0.0.1:8801` | `panda01` | `panda_isaac` |
| FunctionBay | `http://127.0.0.1:8801` | `rdfp01` | `panda_functionbay` |
| mock | `http://127.0.0.1:8801` | `mock01` | `panda_mock` |

시뮬레이터, 제어 스택, 트윈 기동 절차는 [로봇 트윈 사용자 가이드](../../../ros/rdfp_ws/docs/twin/로봇_트윈_사용자_가이드.md)를 따른다.

### 2.3 CLI 사전 검사와 Python 직접 호출

각 CLI는 동작을 시작하기 전에 다음 조건을 검사한다.

| CLI 명령 | 사전 검사 항목 |
|---|---|
| `robot-twin-pick` | MoveGroup 준비 상태 + 백엔드(`panda_mock` 또는 `panda_isaac`). FunctionBay 트윈에서는 이동 전에 거부한다 |
| `robot-twin-stack` | MoveGroup 준비 상태 + 백엔드(`panda_isaac`). `--any-backend`로 백엔드 검사를 생략할 수 있다(디버그 전용) |
| `robot-twin-collect` | MoveGroup 준비 상태 + 백엔드(`panda_isaac`) + `session_state` 가용성. 백엔드 검사는 비활성화할 수 없다 |
| `robot-twin-collect-peg` | MoveGroup 준비 상태 + 트윈 메타데이터에 `fixtures` 변수 존재 여부 + `session_state` 가용성 |
| `robot-twin-peg` | 트윈 메타데이터에 `fixtures` 변수 존재 여부 |
| `robot-twin-reset` | 카탈로그 조회 또는 `reset_scene` 호출(팔 이동 명령 없음) |

Python 코드에서 `stack()`이나 `collect()` 같은 함수를 직접 호출할 때는 CLI의 사전 검사가 자동으로 실행되지 않는다. 필요한 `require_backend()` 및 `twin.health()` 확인은 호출자가 직접 수행해야 한다.

---

## 3. 장면 초기화 (`scene_reset`)

`scene_reset`은 트윈에 선언된 장면 레시피에 따라 물체 배치를 초기화한다. 로봇 팔을 직접 움직이지는 않지만, 서버의 `reset_scene` 연산은 `scene`과 `arm` 자원을 함께 점유하므로 팔 이동 중에는 `409 RESOURCE_BUSY`로 거부된다.

### 3.1 CLI 사용법

```bash
# 연결된 트윈이 제공하는 레시피 목록 조회
uv run robot-twin-reset --list

# 기본 레시피(initial)로 초기화
uv run robot-twin-reset --scene initial

# 무작위 레시피에 seed를 지정해 재현 가능한 배치 생성
uv run robot-twin-reset --scene two_objects --seed 100
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--scene` | `initial` | 실행할 레시피 이름(`initial`은 Isaac 트윈 기본 제공) |
| `--seed` | 생략 시 무작위 | 무작위 레시피의 난수 시드. 생략하면 새 시드를 생성해 출력한다 |
| `--list` | 비활성 | 레시피 이름 목록만 출력하고 종료한다 |
| `--no-check` | 비활성 | `scene_objects` 갱신 대기와 관측 위치 출력을 생략하고 리셋 연산만 실행한다 |

### 3.2 Python API와 갱신 대기의 한계

- **`scene_reset.scene_names(twin)`**: `reset_scene` 연산 카탈로그의 `inputs_schema.properties.scene.enum`을 읽어 정렬된 목록을 반환한다. 연산이 없거나 enum 목록이 비어 있으면 `None`을 반환한다. `None`은 카탈로그에서 목록을 얻지 못했다는 뜻이며, HTTP 예외는 호출자에게 그대로 전달된다.
- **`stack.reset_scene(twin, scene, seed)`**: 기본 CLI 경로(`--no-check` 미지정)가 사용하는 함수로, 리셋 실행 후 `await_fresh_scene()`을 호출해 `scene_objects`의 수신 시각(없으면 원본 시각)이 갱신되기를 기본 2회, 최대 5초 기다린다.

> **주의:** `await_fresh_scene()`의 갱신 대기는 강제 성공 조건이 아니다. 타임스탬프가 없는 환경에서는 즉시 통과하며, 시간 초과 시 경고를 출력하고 `False`를 반환하지만 `reset_scene()` 자체를 중단하지 않는다. 시간 초과 경고가 발생했다면 `scene_objects`를 직접 확인한 뒤 후속 작업을 진행해야 한다. 팔의 물리적 정착을 확인하는 `ops.wait_until_still()`과는 목적이 다르다.

---

## 4. 집기와 놓기 (`pick_n_place`)

`pick_n_place`는 Panda Hand TCP 기준으로 물체를 집어 지정한 위치·자세에 내려놓는 기본 시퀀스를 제공한다.

### 4.1 기본 함수

| 함수 | 수행 단계 | 반환값 |
|---|---|---|
| `pick(twin, above, grasp, *, require_grasp=True)` | 열기 → 접근 → 하강 → `grasp` → 팔 관절 정착 대기 → 상승 (`above`·`grasp`는 TCP pose) | 성공 여부(`bool`) |
| `pick_failure(twin, above, grasp, *, require_grasp=True)` | `pick()`과 동일 | 성공 시 `None`, 실패 시 중단 단계와 사유 문자열 |
| `place(twin, above, target)` | 접근 → 하강 → 열기 → 상승 (물체를 쥔 상태에서 시작) | 성공 여부(`bool`) |
| `place_failure(twin, above, target)` | `place()`와 동일 | 성공 시 `None`, 실패 시 중단 단계와 사유 문자열 |
| `return_home(twin, home='ready')` | 지정한 named target으로 복귀 | 기반 헬퍼의 `reached` (`bool`) |

- **직선 이동 정착 확인:** 내부 이동 헬퍼는 TCP 좌표를 `to_arm_command()`로 변환한 뒤 `settle_sec=10.0`(고정 대기가 아닌 정착 대기 상한)으로 도달을 판정한다. 미도달이나 정착 실패 시 다음 단계로 진행하지 않고 중단한다.
- **예외 전파:** 통신 오류, 요청 거부(`TwinError`), 연산 예외(`OperationFailed`)는 모두 `False`로 변환되지 않고 호출자에게 전파될 수 있다.
- **그리퍼 판정 필드:** 현재 `pick`·`place`의 열림 판정은 호환 필드 `reached_goal`을, `pick`의 파지 판정은 `stalled`를 참조한다. 기반 헬퍼 `set_gripper()`는 트윈 응답에 `at_goal`이 있고 `reached_goal`이 없을 때 호환 필드를 채워 준다.
- **`require_grasp=False` / `--allow-empty-grasp`:** `stalled=False`인 빈손 상태만 허용하는 mock 전용 우회 옵션이다. **그리퍼 연산 자체의 실패나 시간 초과는 무시하지 않으므로**, mock에서 `grasp` 연산이 시간 초과로 실패하면 시퀀스 완주가 보장되지 않는다. 실제 물체를 다루는 작업에서는 이 옵션을 사용하지 않는다.

### 4.2 CLI 실행

`robot-twin-pick`은 `reset_scene` 결과의 첫 번째 물체를 대상으로 `geometry.grasp_pose_of()`를 사용해 파지 pose를 생성하고, 베이스 z축을 기준으로 `--angle`만큼 회전한 위치·자세에 내려놓는다. 세션·에피소드 경계는 생성하지 않는다.

```bash
uv run robot-twin-pick --scene one_cube --seed 7 --angle 30
```

- **기본값:** `scene=one_cube`, `seed=0`, `angle=30°`(위에서 볼 때 반시계 방향이 양수), `clearance=0.10 m`, `home=ready`. `-x`/`-y`/`-z`로 파지 좌표를 축별로 덮어쓸 수 있다.
- **복귀 처리:** 집기·놓기가 성공한 뒤 `return_home()`을 호출한다. 복귀 결과가 `False`여도 이미 완료된 놓기 작업의 성공 결과를 뒤집지 않으나, 복귀 중 발생한 예외는 전파된다. `place()` 함수 자체에는 복귀가 포함되지 않는다.

### 4.3 Python 조합 예제

다음 예제는 Isaac 환경에서 `block_a`를 집어 베이스 z축 기준으로 30° 회전한 위치에 내려놓는다. 실행하면 연결된 Isaac 환경의 로봇이 움직인다. 장면과 작업 경로는 실제 설정에 맞춰 준비한다.

```python
from robot_twin_client.client import RobotTwinClient, require_backend
from robot_twin_client.geometry import above_of, grasp_pose_of, rotated_about_base_z
from robot_twin_client.pick_n_place import pick, place, return_home


def main():
    twin = RobotTwinClient(twin_id='panda01')
    require_backend(twin, 'panda_isaac', purpose='집기·놓기 예제')
    if twin.health().get('move_group') != 'READY':
        raise RuntimeError('MoveGroup 미준비')

    objects = twin.read('scene_objects')['objects']
    grasp = grasp_pose_of(objects['block_a'])
    target = rotated_about_base_z(grasp, 30.0)

    if not pick(twin, above_of(grasp, clearance_m=0.15), grasp):
        raise RuntimeError('집기 중단 — 현재 위치와 파지 상태를 확인해야 한다')
    if not place(twin, above_of(target, clearance_m=0.15), target):
        raise RuntimeError('놓기 중단 — 놓기 전후 어느 단계인지 확인해야 한다')
    if not return_home(twin):
        print('놓기는 완료했으나 ready 복귀를 확인하지 못했습니다.')


if __name__ == '__main__':
    main()
```

`pick()`과 `place()`가 내부에서 TCP 보정을 수행하므로 입력 pose에 `to_arm_command()`를 중복 적용하지 않는다. 물체가 의도한 위치에 안착했는지는 `scene_objects`로 별도 확인한다.

---

## 5. 물체 쌓기 (`stack`)

`stack`은 한 물체(`source`)를 집어 다른 물체(`base`)의 상면 위에 쌓는다. 물체 치수(`type`, `dimensions`)가 필요하므로 `reset_scene` 출력이 아니라 `scene_objects` 변수를 읽어 목표 높이를 계산한다.

### 5.1 동작 절차와 파지 오프셋 실측 보정

물체를 잡은 뒤 들어 올리면 손가락 사이에서 미끄러짐이 발생할 수 있다. `stack()`은 들어 올린 상태에서 **`held_offset()`으로 손끝(TCP)과 물체 중심의 실제 차이를 측정**한 뒤, 그 오프셋을 목표 좌표에 반영해 내려놓는다.

```mermaid
flowchart LR
    A["1. scene_objects 조회<br/>source·base 위치·치수 확인<br/>공통 이송 높이 계산"] --> B["2. pick_failure()<br/>source 집기 및 상승"]
    B --> C["3. held_offset()<br/>TCP − 물체 중심<br/>실측 오프셋 계산"]
    C --> D["4. base 재조회 및 목표 계산<br/>상면 + 반높이 + gap + 오프셋"]
    D --> E["5. place_failure()<br/>파지 자세 유지하며 놓기"]
    E --> F["6. return_home()<br/>(home 지정 시 복귀)"]
```

- **목표 높이 계산:** `base 상면 z + source 반높이 + gap_m(기본 0.004 m) + offset['z']`로 TCP z 목표를 산출하고, x·y에도 실측 오프셋을 더한다. 이송·놓기 중에는 파지 시 사용한 손목 자세(`orientation`)를 그대로 유지한다.
- **복귀 결과:** 놓기 이후 `return_home()`이 `False`를 반환해도 쌓기 시퀀스의 성공 결과는 유지된다. 다만 복귀 중 발생한 예외는 호출자에게 전파될 수 있다.
- **시퀀스 완료와 작업 성공의 구분:** `stack()`의 `True`(또는 `stack_failure()`의 `None`)는 동작 시퀀스가 끝났음을 의미할 뿐이다. 물체가 실제로 받침 위에 얹혔는지는 반드시 `verify_stacked()`로 판정한다.

### 5.2 주요 함수와 판정 기준

| 함수 | 역할 및 반환값 |
|---|---|
| `stack(twin, source_name, base_name, *, clearance_m=0.15, gap_m=0.004, require_grasp=True, home='ready')` | 현재 배치에서 쌓기 시퀀스 실행(`bool`). 장면을 리셋하지 않는다 |
| `stack_failure(...)` | `stack()`과 동일. 성공 시 `None`, 실패 시 `'집기: ...'` 또는 `'놓기: ...'` 문자열 반환 |
| `reset_and_stack(twin, source_name, base_name, *, scene='two_objects', seed=0, **kwargs)` | 장면 리셋 및 대상 존재 확인 후 `stack()` 실행 |
| `held_offset(twin, name)` | 들어 올린 뒤 측정한 `TCP 위치 − 물체 중심` 오프셋(`{'x', 'y', 'z'}`) |
| `verify_stacked(twin, source_name, base_name, *, lateral_tol_m=0.02)` | `{'stacked', 'lateral_m', 'height_gap_m', 'expected_gap_m'}` 반환 |
| `repeat_stack(..., times=N)` | N회 반복 평가. 회차별 `{'index', 'seed', 'ok', 'check' 또는 'error'}` 목록 반환 |

**`verify_stacked()` 성공 기준:**
- 수평 중심 거리(`lateral_m`) ≤ `lateral_tol_m` (기본 `20 mm`)
- 실제 중심 높이차(`height_gap_m`)와 기대 높이차(`expected_gap_m`, 두 물체 반높이의 합)의 차이 ≤ `8 mm`
- 장시간 안정성이나 접촉력은 검사하지 않는다.

**`half_height_of(obj)` 반높이 계산 규칙 (`shape_msgs/SolidPrimitive` 규약):**

| 물체 `type` (생략 시 `box`) | `dimensions` 순서 | 반높이 계산 |
|---|---|---|
| `box` | `[x, y, z]` | `z / 2` |
| `cylinder`, `cone` | `[높이, 반지름]` | `높이 / 2` |
| `sphere` | `[반지름]` | `반지름` |

지원하지 않는 `type`은 `ValueError`를 발생시킨다. `dimensions`는 필수이며 물체 기울기에 따른 높이 보정은 수행하지 않는다.

### 5.3 CLI 및 Python 실행

```bash
# 새 배치에서 1회 쌓기 (재현 가능한 seed 지정)
uv run robot-twin-stack --source block_a --base cylinder_a --seed 100

# 현재 배치를 유지한 채 쌓기
uv run robot-twin-stack --source block_a --base cylinder_a --no-reset

# 10회 반복 평가 (세션·에피소드 경계 생성 안 함)
uv run robot-twin-stack --repeat 10 --seed 100
```

- `--repeat N`은 `N >= 1`이어야 하며, `N > 1`과 `--no-reset`은 함께 사용할 수 없다.
- 반복 평가 순서는 매 회 **`return_home` → `reset_scene` → `stack` → `verify_stacked`**다. `--seed`를 지정하면 n회차 시드는 `seed + n - 1`이며, 생략하면 매 회 무작위 시드를 생성해 출력한다.
- 단일 리셋 실행도 `--seed`를 생략하면 무작위 정수를 생성하고 재현용 seed를 출력한다. `--no-reset`이면 seed를 사용하지 않는다.
- 반복 중 처리 대상 실패가 발생하면 다음 회차 전에 그리퍼 열기를 시도하고 계속 진행한다. 다만 회차 전 복귀나 회차 후 `verify_stacked()`에서 발생한 예외는 반복을 종료시킬 수 있다. 이 복구 정책을 peg 작업에 적용하지 않는다.

```python
from robot_twin_client.stack import reset_and_stack, verify_stacked

# twin은 준비된 Isaac 클라이언트(panda_isaac)
completed = reset_and_stack(twin, 'block_a', 'cylinder_a', seed=100)
check = verify_stacked(twin, 'block_a', 'cylinder_a') if completed else None
ok = bool(completed and check and check['stacked'])
print({'sequence_completed': completed, 'ok': ok, 'check': check})
```

---

## 6. Peg 삽입 (`peg_in_hole`)

`peg_in_hole`은 FunctionBay 씬에서 서 있는 `peg`을 한 고정물에서 다른 고정물로 옮겨 삽입한다. 대표 고정물은 `peg_hole_round_16`과 `peg_tray_round_16`이며, 실제 목록은 연결된 트윈의 `fixtures` 변수에서 읽는다.

### 6.1 주요 함수

| 함수 | 입력 및 반환값 |
|---|---|
| `pick_peg(twin, *, verbose=True)` | peg을 집은 뒤 `peg 중심 z − grasp_center z` 파지 간격(`gap`, m)을 반환 |
| `place_peg(twin, destination, gap, *, travel_z=0.150, verbose=True)` | 측정된 `gap`을 사용해 목적지에 삽입. `{'destination', 'seated': True, 'error_m'}` 반환 |
| `move_peg(twin, destination=None, *, go_home=True, verbose=True)` | 집기·삽입을 연결 실행하고 `source` 정보 포함 반환. 목적지 생략 시 반대 고정물 자동 선택 |

`move_peg()`는 동작 시작 전에 목적지 존재 여부와 출발·목적지 중복을 검사한다. `place_peg()`를 단독 호출할 때는 직전 `pick_peg()`에서 얻은 `gap`을 전달해야 한다(참고: MCP 도구의 입력 파라미터 이름은 `grasp_gap_m`이지만 Python 함수의 인자 이름은 `gap`이다).

### 6.2 판정 흐름과 기준

```mermaid
flowchart TB
    READ["출발·목적지 확인 및<br/>peg 기울기 검사"] --> VALID{"대상과 자세가 유효한가?"}
    VALID -->|아니오| STOP["실행 거부 · 상태 확인"]
    VALID -->|예| PICK["열기 → 접근·하강 → grasp<br/>at_goal 확인 · 파지 간격 측정"]
    PICK --> GEOM{"완전 삽입 시 손끝이<br/>고정물 상면 위에 남는가?"}
    GEOM -->|아니오| HOLD["절차 중단 (holding=True)<br/>자동 열기·재시도 금지"]
    GEOM -->|예| ALIGN["이송 · peg 바닥 끝 정렬<br/>기울기 · 반경 여유 확인"]
    ALIGN --> DESCEND["접촉 하강<br/>(위치 오차 허용, 정착 확인 필수)"]
    DESCEND --> SETTLE{"팔 정착 확인 성공?"}
    SETTLE -->|아니오| HOLD
    SETTLE -->|예| SEAT{"착석 높이 · 밀림 조건 충족?"}
    SEAT -->|아니오| HOLD
    SEAT -->|예| RELEASE["열기 → 상승 → 오차 반환"]
    PICK -.->|파지 후 실패| HOLD
    ALIGN -.->|실패| HOLD
```

그림은 주요 판정의 요약이다. 이동과 관측 읽기에도 예외가 발생할 수 있다. 절차 중단은 후속 작업을 진행하지 않는다는 뜻이며, 물리적 정지 명령을 뜻하지 않는다.

| 판정 항목 | 기준 및 동작 |
|---|---|
| 기울기 (`UPRIGHT_LIMIT_DEG`) | `15°` 초과 시 거부. 집기 전·후 및 삽입 하강 전에 검사한다 |
| 기하 사전 확인 | 파지 간격, peg 수직 반높이, 고정물 바닥으로 완전 삽입 목표를 계산해 손끝이 고정물 상면 이하로 내려가면 이동 전에 거부한다 |
| 바닥 끝 정렬 (`ALIGN_PASSES`, `ALIGN_MARGIN`) | peg 바닥 끝 위치를 최대 3회 보정한다. 반경 여유가 알려진 경우 정렬 오차가 여유의 `40%` 미만이어야 하강한다 |
| 착석 확인 (`SEAT_TOL`, `SEAT_LATERAL_TOL`, `RIDE_LIMIT`) | peg 중심 z와 입구 z의 차이가 `3 mm` 미만이고, 수평 어긋남이 `2 mm` 이하이고, 초기 파지 간격 대비 밀림이 `4 mm` 이하일 때 착석으로 판정한다 |

**주요 기하·타이밍 상수** (`peg_in_hole.py` 기준):

`APPROACH_Z`와 `TRAVEL_Z`는 베이스 기준 절대 z 목표이며, `FINGERTIP_OFFSET`과 `FINGERTIP_CLEARANCE`는 상대 거리다.

| 상수 | 값 | 의미 |
|---|---|---|
| `FINGERTIP_OFFSET` | `0.044 m` | `grasp_center`에서 실제 손끝까지의 수직 오프셋 |
| `FINGERTIP_CLEARANCE` | `0.010 m` | 파지 시 손끝과 바닥 사이의 최소 여유 높이 |
| `APPROACH_Z` / `TRAVEL_Z` | `0.120 m` / `0.150 m` | 접근 높이 / 이송 높이 |
| `SETTLE_SEC` | `15.0 s` | 팔 정착 대기 상한 |
| `STALE_TOLERANCE_SEC` | `10.0 s` | 품질이 일시적으로 저하된 변수의 갱신 대기 상한 |

### 6.3 CLI 실행 및 중단 처리

```bash
# 현재 상태와 목적지 판별만 출력(로봇 이동 없음)
uv run robot-twin-peg --dry-run

# 목적지 생략 시 현재 위치의 반대 고정물로 이동
uv run robot-twin-peg

# 목적지 지정 및 시작·종료 시 ready 복귀 생략
uv run robot-twin-peg peg_tray_round_16 --no-home
```

- **`--dry-run` 범위:** 상태와 목적지 판별까지만 수행하며, 경로·파지·삽입 가능성을 시뮬레이션하지 않는다.
- **`--no-home` 미지정 시:** 시작과 종료에 `ready` 이동을 요청하지만, `move_peg()`는 해당 복귀의 `reached=False`를 실패 조건으로 삼지 않는다.
- **`PegInHoleError(holding=True)`:** 자동으로 그리퍼를 열지 않고 실제 파지 상태와 고정물 위치를 확인해야 한다는 표시다. 실제 파지를 다시 측정한 불리언은 아니다. 제공 FunctionBay 씬에서 고정물 밖으로 물체를 잃으면 보통 시뮬레이터 재시작이 필요하다. 제공 트윈 설정에는 `reset_scene`이 없다. `holding=True`는 일부 관측·도달 실패에서도 보수적으로 설정되며, 반대로 `holding=False`나 일반 통신 예외만으로 빈손·안전 상태를 단정해서는 안 된다.
- **정착 대기의 구분:** 팔 이동의 정착 판정이 `SETTLE_TIMEOUT`이면 접촉 하강에서도 예외를 발생시켜 후속 절차를 중단한다. 반면 쥔 peg 의 흔들림은 **기다리지 않고 한 주기를 평균한다**(2026-12-17). 흔들림은 감쇠하지 않아(주기 1.85 s) 멎기를 기다릴 수 없고, 그 순간의 표본 하나로 재면 진폭(t1 실측 ±0.16~0.35 mm)만큼 틀린다 — 그것이 구멍 정렬 기준(0.20 mm)과 같은 크기라 2026-12-17 50회 중 9회가 정렬 거부로 실패했다. 지금은 정렬 회차마다 바닥점과 tcp 를 한 주기(`SWING_PERIOD_SEC`) 동안 짝지어 읽어 흔들림 중심을 쓴다(정렬 1회에 약 2 s 추가). 그 9개 배치를 다시 돌리니 모두 정렬 1회 · 남은 오차 0.03~0.10 mm 로 앉았다. 흔들림 크기는 들어올림 속도가 정하므로 `LIFT_VELOCITY_SCALING` 은 0.06, 쥔 채 이송(`TRAVERSE_VELOCITY_SCALING`)은 0.10 이다. 놓은 뒤 빈 그리퍼는 `RETREAT_VELOCITY_SCALING` 0.255 로 빠르게 올린다(2026-12-09).

---

## 7. 학습 데이터 수집 (`collect`)

`collect`는 **Isaac 환경의 쌓기 작업**을 세션·에피소드 경계로 감싸 학습 데이터를 수집한다. 다른 작업에 범용으로 적용하는 래퍼가 아니며, 경계를 생성하지 않는 `robot-twin-stack --repeat`과 역할이 다르다.

### 7.1 `collect`와 `stack --repeat`의 차이

| 구분 | `robot-twin-stack --repeat` | `robot-twin-collect --repeat` |
|---|---|---|
| 목적 | 쌓기 성공률 반복 평가 | 학습 데이터 에피소드 수집 |
| 세션·에피소드 경계 | 생성하지 않음 | `start_session` / `start_episode` / `stop_episode` / `stop_session` 호출 |
| 회차 준비 순서 | `return_home` → `reset_scene` | `reset_scene` → `return_home` (둘 다 에피소드 밖) |
| 이전 열린 세션 정리 | 해당 없음 | CLI가 시작 전 `_close_stale_session()`으로 자동 정리 |
| 백엔드 검사 생략 | `--any-backend` 허용 | 불가 (`panda_isaac` 필수) |

### 7.2 수집 시스템 구성과 사전 기동

`robot-twin-collect`는 HTTP로 쌓기 작업을 실행하고 세션·에피소드 경계를 요청한다. **영상과 rosbag 파일의 저장은 별도의 기록 프로세스가 담당한다.** Isaac 제어 스택·트윈 외에 다음 프로세스가 함께 실행 중이어야 한다.

| 구성 요소 | 역할 |
|---|---|
| `rdfp_collect` launch | 세션 상태 제어(`session_control_node`) 및 MP4 영상 레코더 |
| rosbag 녹화 (`rdfpctl bag record` 또는 `./scripts/rosbag.sh record`) | `config/recording_topics.list`의 ROS 토픽 기록 (`Ctrl+C`로 정상 종료해야 `metadata.yaml` 생성) |
| `robot-twin-collect` | HTTP로 작업 실행 및 세션·에피소드 경계 요청 |

Isaac 환경에서는 `rdfp_ws`에서 통합 명령이나 수집 스크립트로 수집 계층과 rosbag을 함께 시작할 수 있다.

```bash
# rdfp_ws에서 수집 계층 + rosbag (+ 제어 스택·트윈) 일괄 시작
rdfpctl collect start panda_isaac --with-stack
# 또는 원본 스크립트: ./scripts/run_collect_isaac.sh --with-stack
```

구성 요소를 별도 터미널에서 수동으로 실행할 때는 다음 순서를 따른다.

```bash
# 터미널 A: 수집 계층
ros2 launch rdfp rdfp_collect.launch.py backend:=panda_isaac

# 터미널 B: rosbag 녹화 (Ctrl+C로 종료)
./scripts/rosbag.sh record --rosbag-dir /data/rdfp/rosbag
```

> **주의:** MP4 레코더로 기록하는 카메라 토픽을 rosbag 녹화 목록에 중복 포함하면 적재(`import`) 시 `image_streams`의 UNIQUE 제약 충돌이 발생한다. 녹화 토픽과 적재 절차는 [수집 계층 얹기 절차서](../../../ros/rdfp_ws/docs/collect/수집_계층_얹기_절차서.md), [rosbag 명령 가이드](../../../ros/rdfp_ws/docs/collect/rosbag_명령_가이드.md), [데이터셋 적재 운영 가이드](../../../ros/rdfp_ws/docs/collect/데이터셋_적재_운영_가이드.md)를 참고한다.

### 7.3 수집 경계 흐름

```mermaid
flowchart TB
    CLI["CLI 사전 점검<br/>백엔드 · session_state 확인<br/>이전 열린 경계 정리"] --> SESSION["start_session"]
    SESSION --> RESET["에피소드 밖: reset_scene → return_home"]
    RESET --> READY{"준비 성공?"}
    READY -->|아니오| FAIL["회차 실패 (episode=False)<br/>에피소드 열지 않음"]
    READY -->|예| OPEN["start_episode"]
    OPEN --> STACK["에피소드 안: stack_failure → verify_stacked"]
    STACK -->|"완료 또는 처리 대상 실패"| CLOSE["stop_episode<br/>outcome · metadata(error 포함) 기록"]
    STACK -.->|"미처리 예외"| EXIT["반복 이탈<br/>stop_episode 생략 가능"]
    CLOSE --> NEXT{"남은 회차?"}
    FAIL --> NEXT
    NEXT -->|예| RESET
    NEXT -->|아니오| FINISH["finally: stop_session 요청"]
    EXIT --> FINISH
```

배치 초기화(`reset_scene`)와 대기 자세 복귀(`return_home`)는 학습 대상 동작이 아니므로 에피소드 **밖**에서 수행한다. 다만 에피소드 안의 `stack()` 종료 시 복귀(`--home`)는 에피소드 구간에 포함될 수 있다.

### 7.4 함수 및 CLI 실행

| 함수 | 책임 |
|---|---|
| `collect_episode(twin, source_name, base_name, *, scene='two_objects', seed=0, home='ready', **kwargs)` | 열린 세션 내에서 배치·복귀 후 에피소드 1건을 실행·종료하고 결과 dict 반환 |
| `collect(twin, source_name, base_name, *, times, task_label='stack_block_on_cylinder', scene='two_objects', seed=None, progress=None, **kwargs)` | 세션을 열고 N회 반복 수집한 뒤 `finally`에서 세션 종료 요청 |

```bash
uv run robot-twin-collect --repeat 20 --seed 100 --summary-json out.json
```

- **기본값:** `source=block_a`, `base=cylinder_a`, `scene=two_objects`, `task_label=stack_block_on_cylinder`, `repeat=1`, `gap=0.004`, `clearance=0.15`, `home=ready`.
- **시드 선택:** seed를 지정하면 회차마다 1씩 증가하고, 생략하면 매 회 무작위로 생성한다.
- **바로잡기 시연(섭동):** `--perturb-prob P`(0~1)를 주면 집기 · 놓기 단계마다 확률 P 로, 접근 지점(`above`) 뒤에 바른 xy 그대로 섭동 높이까지 내려가는 하강 D, 그 높이에서 수평으로 일부러 빗나가는 이동 P(`--perturb-min-mm`~`--perturb-max-mm`, 기본 5~35 mm · yaw ±`--perturb-yaw-deg`, 기본 6°), 바른 자리로 돌아오는 이동 C 를 넣는다. 가리는 것은 P 뿐이다. P 의 `operation_id` 를 에피소드 `metadata.perturbation.masked_operations` 에 남기고, export 가 그 구간을 학습에서 가린다. 섭동하지 않은 회차에도 `perturbation` 키를 남기며, P · C 가 실패하면 그 회차는 실패로 닫는다. 생략하면 섭동하지 않는다(트윈은 P 의 id 를 결과에 싣는 버전이어야 한다). 설계: rdfp_ws `docs/learning/fb_바로잡기_시연_수집_설계.md`.
- **사전 세션 정리:** CLI는 `collect()` 호출 전에 `_close_stale_session()`으로 이전 실행에서 남은 `IN_EPISODE`(failure로 종료)와 `IN_SESSION`을 정리한다. `collect()`를 Python에서 직접 호출할 때는 이 정리가 실행되지 않으며, 다른 작업이 기록 중일 때 수집 CLI를 동시에 실행하면 안 된다.

### 7.5 결과 기록, 출력 모드, 예외 처리 및 종료 코드

- **성공 판정 및 실패 사유 기록:** 성공 회차는 `stack_failure()`가 `None`이고 `verify_stacked()['stacked']`가 `True`인 경우다. 에피소드 `metadata`에는 `seed`, `scene`, `source`, `base`, `placed`, `sequence_completed`, 그리고 가능한 `check`·`error`가 기록된다. 실패 회차의 `error`에는 중단 단계와 사유(예: `'집기: 하강 실패 (오차 7.6 mm)'`, `'얹히지 않았다 (가로 어긋남 …, 높이차 …)'`)가 저장되어 이후 `rdfpctl bag episodes --result failure`의 `reason` 열에서 확인할 수 있다.
- **출력 모드:** 기본 실행에서는 에피소드 머리줄(`--- 에피소드 i/N  seed=…`)만 표준 출력에 표시한다. 단계별 진행, 판정 수치, 최종 요약은 `-v`(`--verbose`) 지정 시 출력된다. 시작 전 치명 오류(연결 실패, 백엔드 불일치, `session_state` 오류, 세션 연산 거부)는 `-v` 여부와 무관하게 `stderr`로 출력된다.

| 상황 | 처리 방식 |
|---|---|
| 초기 `ready` 복귀가 `False` | 에피소드를 열지 않고 `episode=False` 회차 실패 반환 |
| 쌓기 중 `KeyError`, `ValueError`, `TwinError`, `OperationFailed`, `TimeoutError` | 실패 사유를 기록하고 `stop_episode` 호출로 진행 |
| 판정 중 `TwinError`, `OperationFailed`, `KeyError` | 판정 실패로 기록하고 `stop_episode` 호출 |
| 처리 목록 외 예외(`RuntimeError`, `URLError`, 사용자 중단 등) | `stop_episode`가 생략될 수 있으며, 바깥 `collect()`의 `finally`가 `stop_session`을 시도 |
| 경계 요청 실패 | 실패 회차로 처리되거나 호출자에게 전파된다. 실제 열린 세션·에피소드 상태를 확인해야 한다 |
| 실패 회차 후 복구 | 다음 회차 전 그리퍼 열기를 시도하나 성공을 보장하지 않음 |
| 마지막 `stop_session` | `twin.run()`으로 호출하므로 서버의 실패 상태를 자동 예외로 변환하지 않음 |

`finally`는 세션 종료 요청을 시도하는 것이며, 통신 장애나 강제 종료 상황에서 정리 성공을 보장하지 않는다. 다음 실행 전에 상태를 확인하고 남은 경계를 정리한다.

요약 JSON에는 회차별 `index`, `seed`, `ok`, `episode`와 가능한 `placed`, `check`, `error`가 기록된다. `-v`를 지정하면 마지막에 전체 회차 수·에피소드 수·작업 성공 수와 에피소드를 남기지 못한 회차의 seed를 출력한다.

> **주의:** **전체 회차 수, 기록된 에피소드 수(`episode=True`), 작업 성공 수(`ok=True`)는 서로 다를 수 있다.** 또한 `episode=True`는 세션 경계 요청이 성공했다는 뜻일 뿐, 실제 MP4·bag 파일이 디스크에 기록되었음을 보장하지 않는다. 수집 후에는 `--summary-json` 출력과 실제 기록 파일을 함께 확인해야 한다.

| 수집 결과 | CLI 종료 코드 |
|---|:-:|
| 모든 회차가 에피소드를 남김(작업 실패 에피소드 포함 — 실패도 유효한 학습 데이터) | `0` |
| 에피소드를 남기지 못한 회차가 1건 이상 있음 | `1` |
| 잘못된 인자(`--repeat < 1` 등) | `2` |
| 사용자 중단(`Ctrl+C`, 세션 종료 시도 후 종료) | `130` |

---

## 8. CLI 레퍼런스

이 패키지가 제공하는 콘솔 스크립트 6개 중 MCP(`robot-twin-mcp`)를 제외한 작업·수집 명령 5개의 요약이다. 모든 명령의 기본 서버 주소는 `--url http://127.0.0.1:8801`이다.

> **옵션 이름 주의:** 트윈 ID 옵션은 `robot-twin-peg`만 **`--twin`**(기본값 `rdfp01`)이고, 나머지 4개 명령은 **`--twin-id`**(기본값 `panda01`)다.

| 명령 | 기본 트윈 ID (옵션명) | 주요 추가 옵션 | 정상 경로 종료 코드 |
|---|---|---|---|
| `robot-twin-reset` | `panda01` (`--twin-id`) | `--scene`, `--seed`, `--list`, `--no-check` | 성공 `0`, 처리된 실패 `1` |
| `robot-twin-pick` | `panda01` (`--twin-id`) | `--scene`, `--seed`, `-x/-y/-z`, `--clearance`, `--angle`, `--home`, `--allow-empty-grasp` | 시퀀스 성공 `0`, 처리된 실패 `1` |
| `robot-twin-stack` | `panda01` (`--twin-id`) | `--source`, `--base`, `--scene`, `--seed`, `--repeat`, `--no-reset`, `--gap`, `--clearance`, `--home`, `--any-backend`, `--allow-empty-grasp` | 판정 성공 `0`, 실패 `1`, 인자 오류 `2` |
| `robot-twin-peg` | `rdfp01` (`--twin`) | 목적지 위치 인자, `--dry-run`, `--no-home` | 완료·dry-run `0`, 처리된 실패 `1` |
| `robot-twin-collect` | `panda01` (`--twin-id`) | `--source`, `--base`, `--scene`, `--seed`, `--repeat`, `--gap`, `--clearance`, `--home`, `--task-label`, `--summary-json`, `-v`/`--verbose` | 전 회차 기록 `0`, 누락·실패 `1`, 인자 오류 `2`, 중단 `130` |

파서의 잘못된 인자 입력은 일반적으로 종료 코드 `2`로 처리한다. 처리되지 않은 예외는 traceback과 함께 종료될 수 있다.

각 명령의 상세 옵션은 `uv run <명령> --help`로 확인한다. `python -m robot_twin_client`는 `pick` CLI로 연결되지만, 의도를 명확히 하기 위해 콘솔 명령 사용을 권장한다.

---

## 9. 문제 해결

| 증상 | 주요 원인 | 조치 |
|---|---|---|
| `WrongBackend` 오류 | 접속한 트윈의 백엔드가 작업 요구 백엔드와 다름 | 트윈 ID 대신 `twin.meta()['backend']`로 실행 중인 환경을 확인한다 |
| `409 RESOURCE_BUSY` | 다른 연산이 `arm`, `gripper`, `scene` 자원을 점유 중 | `/resources`에서 점유 중인 연산을 확인하고 종료 후 재시도한다 |
| 접근·하강·상승 실패 | 좌표 기준 불일치, 정착 전 관측, 도달 불가 자세 | `pick_failure()`·`stack_failure()`로 중단 단계와 오차를 확인하고 목표·프레임을 점검한다 |
| 쌓기 시퀀스는 완료됐으나 `stacked=False` | 파지 중 미끄러짐, 물체 치수 불일치, 안착 이탈 | `verify_stacked()`의 `lateral_m`·`height_gap_m`과 `held_offset()` 출력값을 확인한다 |
| `PegInHoleError` (`holding=True`) | 기하 여유 부족, 정렬 실패, 미착석 상태로 절차 중단 | 자동 놓기·재시도를 중단하고 실제 파지 상태와 고정물 위치를 먼저 확인한다 |
| `robot-twin-collect` 종료 코드 `1` 및 에피소드 부족 | 리셋·복귀·세션 경계 요청 실패로 일부 회차가 누락됨 | `-v` 출력의 누락 회차 seed와 `--summary-json`의 `episode`·`error` 필드를 확인한다 |
| `robot-twin-collect` 종료 코드 `0`이나 기록 파일 부족 | 경계 요청은 성공했으나 수집 계층 또는 rosbag 녹화가 중단됨 | `rdfp_collect`·rosbag 프로세스 상태와 실제 MP4·bag 파일 생성 여부를 확인한다 |

---

## 10. 테스트 및 참고 자료

### 10.1 단위 테스트

작업·수집 테스트는 가짜 트윈과 시계를 사용하므로 실제 로봇을 움직이지 않는다.

```bash
# 작업 및 수집 모듈 테스트
uv run --env-file .env pytest \
  tests/test_pick.py tests/test_reset_and_pick_and_place.py \
  tests/test_stack.py tests/test_peg_in_hole.py \
  tests/test_collect.py tests/test_scene_reset.py

# 기반 계층 및 MCP 포함 전체 테스트
uv run --extra mcp --env-file .env pytest
```

`.env` 파일은 ROS 2가 적용된 셸에서 시스템 pytest 플러그인이 자동 로드되어 충돌하는 것을 방지한다(`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`). 단위 테스트 통과는 실제 물리 파지, 착석, 영상 기록을 검증하지 않으므로, 새 장면이나 설정 변경 시에는 1회 실행 결과와 기록 파일을 먼저 확인한 뒤 반복 실행한다.

### 10.2 관련 코드 및 문서

- **소스 코드:** [scene_reset.py](../src/robot_twin_client/scene_reset.py) · [pick_n_place.py](../src/robot_twin_client/pick_n_place.py) · [stack.py](../src/robot_twin_client/stack.py) · [peg_in_hole.py](../src/robot_twin_client/peg_in_hole.py) · [collect.py](../src/robot_twin_client/collect.py) · [pyproject.toml](../pyproject.toml)
- **가이드 문서:** [RobotTwinClient 가이드](RobotTwinClient_가이드.md) · [로봇 트윈 MCP 서버 설계 및 운영 가이드](로봇_트윈_MCP_서버_설계_및_운영_가이드.md) · [로봇 트윈 사용자 가이드](../../../ros/rdfp_ws/docs/twin/로봇_트윈_사용자_가이드.md) · [FunctionBay 시뮬레이터 사용법](../../../ros/rdfp_ws/docs/backends/functionbay/펑션베이_시뮬레이터_사용법.md)
- **참고 이미지(보존 자료):** [peg-in-hole 판정 흐름 원본](assets/robot-twin-client_작업_모듈/peg-in-hole_판정_흐름_원본.png) · [수집 경계 구조 원본](assets/robot-twin-client_작업_모듈/수집_경계_구조_원본.png) (세부 접속 정보와 최신 판정 흐름은 이 문서 본문을 따른다)

### 10.3 통합 출처와 보존 자료

기존 작업 모듈 문서와 분리 전 전체 가이드의 내용은 기반 계층·작업 및 데이터 수집·MCP의 세 가이드로 통합되어 있다. 통합 전 Markdown 문서와 작업 모듈 PDF는 삭제되었으며, 이미지 자산은 보존한다.

위 참고 이미지는 2026-10-15 기준 보존 자료다. 접속 정보·종료 보장·판정 흐름은 현재 본문을 따른다. 펑션베이의 과거 실증은 [peg-in-hole MCP 계획·기록](../../../ros/rdfp_ws/docs/backends/functionbay/peg_in_hole_via_mcp_plan.md)에 있다. 이번 문서 병합에서 실제 로봇 시험을 다시 수행하지는 않았다.
