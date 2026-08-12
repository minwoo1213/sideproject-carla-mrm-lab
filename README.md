# 🚗 carla-mrm-lab

**차량 자율주행 Fail-Safe / 최소위험조치(MRM) 시뮬레이터**

주행 중 안전 관련 입력(LiDAR 신호 · 통신/원격운영 링크)이 끊겼을 때,
차량이 이를 **감지**하고, 맥락(교차로·ODD)에 맞는 기동을 **선택**해, 안전하게 **정지(MRM → MRC)**하기까지의 거동을
설계하고 **정량적으로 검증**하는 ROS 2 안전 파이프라인.

![status](https://img.shields.io/badge/status-Behavior%20layer%20complete-brightgreen)
![tests](https://img.shields.io/badge/tests-120%20passing-success)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%E2%88%A9%20Jazzy-blue)
![lang](https://img.shields.io/badge/C%2B%2B17%20%C2%B7%20Python%20%C2%B7%20Go-informational)
![CARLA](https://img.shields.io/badge/CARLA-0.9.16-orange)
![license](https://img.shields.io/badge/license-MIT-lightgrey)

> **면책(Disclaimer).** 본 프로젝트는 **ISO 26262 / ISO 21448(SOTIF)의 개념을 참고한 프로토타입(informed prototype)**이며, 인증되거나 ASIL 등급이 부여된 안전 구현이 **아닙니다**. 시뮬레이션 결과는 실차 안전성의 증거가 될 수 없습니다.

---

## 왜 이 프로젝트인가

실내·실외 자율주행 **로봇**에서 **차량** 자율주행으로 넘어가는 엔지니어의 포트폴리오 사이드 프로젝트로, 세 가지를 동시에 노립니다.

- 🚙 **차량 도메인 채우기** — 업계 표준 시뮬레이터 CARLA + 차량 안전 프레이밍(ISO 26262/SOTIF, UNECE R157, SAE J3016, 정지거리, jerk, 차선유지).
- 🧩 **알고리즘 직접 구현** — fault 주입·감시·모드 판단·기동 선택·중재(arbitration)·독립 AEB 로직을 밑바닥부터 구현(CARLA엔 이런 라이브러리가 없음) → 온전히 본인의 알고리즘 결과물.
- 🔁 **기존 경험의 번역** — 배달로봇 MRM/비상정지 이슈 분석 및 AEB 자동 원인분석(RCA) 시스템 경험을 **차량 도메인 언어로 재표현**.

---

## 🏗️ 아키텍처 — "inside-out"

가장 불안정한 의존성(CARLA)을 **맨 마지막**에 붙이고, 안전 로직은 CARLA 없이 먼저 완성·검증한다.

```
┌─ Layer 1+: ROS 2 안전 파이프라인 (프로젝트의 핵심) ─────────────────────────┐
│  sensor/heartbeat → [Fault Injector] → [Safety Monitor] → /health           │
│                                              │                              │
│                                     [ADS Mode Manager (FSM)] → /ads_mode    │
│                                              │                              │
│                              [MRM Behavior Policy] → /maneuver  (기동 선택) │
│                                              │                              │
│  nominal control ───────→ [Fallback Arbiter] → /cmd_planned                 │
│                                              │                              │
│  /collision_risk ───────→ [AEB Guard (독립 최종 게이트)] → /cmd             │
│                                              │                              │
│                                     [Evaluator] (rosbag2 + report.json)     │
│  ◄── 합성 토픽/rosbag으로 CARLA 없이 완결·테스트 가능                        │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 2: CARLA 통합 (M3) ──────────────────────────────────────────────────┐
│  CARLA 0.9.16 (Docker headless · sync-mode tick 소유) ↔ mrm_carla_bridge    │
│  실 LiDAR·실 ego 속도 발행, MRM 중 brake-only VehicleControl 인가           │
│  /odd_context (맵 지오메트리) + /collision_risk (장애물 센서) 발행           │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 3: Remote Ops / Agent (M2) ──────────────────────────────────────────┐
│  [mock-backend (Go)] ──JSON-RPC 2.0 / newline TCP──► [remote-ops-agent (Go)]│
│  순수 연결 FSM · UDS alive-pulse(양성 신호만) → [mrm_comms_bridge (Py)]     │
│  FreshnessGate(단조 시계) → /comms_heartbeat                                │
│  백엔드 kill = 진짜 세션 소실 fault → comms-LOST → MRM (~1초)               │
└─────────────────────────────────────────────────────────────────────────────┘
```

**설계 포인트 — 상태머신이 둘이다.** 온보드 **안전 결정 FSM**(Layer 1, 결정론적 C++)과, 세션/프로토콜만 다루는 **Agent 연결 FSM**(Layer 3, Go)을 **분리하되 연결**한다. Agent는 안전 결정을 하지 않고 링크 헬스만 파이프라인에 공급한다. Go 모듈은 ROS를 전혀 import하지 않으며(stdlib-only), Python 브리지가 유일한 Go→ROS 경로다.

---

## 📊 진행 현황

| 마일스톤 | 내용 | 상태 | 테스트 |
| ------ | --- | --- | --- |
| **M1** | Layer 1 안전 파이프라인 (합성 토픽, TDD) | ✅ 완료 | 30 |
| **M2** | Layer 3 — Go Remote Ops Agent + mock backend (JSON-RPC 2.0) | ✅ 완료 | 38 (+Go 5패키지 `-race`) |
| **M3** | CARLA 통합 — live 센서소실 e2e | ✅ 완료 | 51 |
| **Behavior** | 맥락/ODD 인지 기동 선택 + 독립 AEB 채널 | ✅ 완료 | 99 |
| **AEB 고도화** | 장애물 분류(VEHICLE/VRU/STATIC) + 접근속도 인지 + fault 분류체계 9종 | ✅ 완료 | **120 / 0 failures** |
| **M4** | Evaluator 리포트·플롯 고도화 + 도메인 브리지 문서 | 🔶 진행 중 | — |

> **핵심 e2e 증거 (live CARLA, 결정론적 launch_testing):**
> - 센서 소실: `NOMINAL → LiDAR DROP → MRM/FC_SENSOR(+0.3s) → ego 8.06→0.0 m/s → MRC(+2.8s)` — 4회+ 무결함 재현
> - 통신 소실: 백엔드 SIGKILL → 에이전트 침묵 → comms-LOST → MRM (~1초)
> - 기동 선택: 교차로 내 fault → **교차로 통과 후 정지** (junction-clear)
> - 독립 AEB: 접근하는 VRU에 조기 제동 / **멀어지는 선행차엔 미제동** (false-positive 방지)

---

## 🧱 구성 요소

| 노드/모듈 | 책임 | 언어 |
| --- | --- | --- |
| **Fault Injector** | 정상 통과, 명령 시 토픽 드롭(DROP) | C++ |
| **Safety Monitor** | 센서/하트비트 헬스체크 (타임아웃 + N연속 누락 디바운스) | C++ |
| **ADS Mode Manager** | 안전 FSM 상태 전이, 실 ego 속도 기반 `vehicle_stopped` | C++ |
| **MRM Behavior Policy** | 순수 결정 캐스케이드: 위치위험 > ODD위반 > fault클래스 기본값 > 안전망 | C++ |
| **Fallback Arbiter** | 기동별 프로파일 실행(`/cmd_planned`), staleness 가드 | C++ |
| **AEB Reflex + Guard** | LiDAR와 독립인 장애물 센서 기반 최종 제동 게이트, 클래스별 TTC/거리 임계값, 접근속도(closing speed) 방향 인지 | C++ |
| **Evaluator** | rosbag2 기록 + 정량 지표 + MRM 트립/기동 적절성 판정 + AEB false-positive 지표 → `report.json` | Python |
| **carla_bridge** | sync-mode tick 소유, ego+LiDAR 스폰, `/odd_context`·`/collision_risk` 발행, MRM 중 brake-only 인가 | Python |
| **remote_ops** (agent/backend) | JSON-RPC 2.0 세션, 순수 연결 FSM(table-tested), UDS alive-pulse | Go |
| **comms_bridge** | 순수 FreshnessGate(단조 시계) — fresh pulse → `/comms_heartbeat` | Python |

> **순수 결정 클래스(ROS 무관) + 얇은 노드 래퍼** 패턴 — 안전 판단·기동 선택·AEB·연결 FSM 전부 프레임워크 없이 <100ms 단위테스트로 검증된다. C++ enum과 메시지 상수는 18개 `static_assert`로 잠금.

---

## 🔀 안전 상태 머신 + 기동 선택

```
NOMINAL ──suspect──► DEGRADED ──recover──► NOMINAL
   │                    │
   └───────lost─────────┴──► MRM ──stopped──► MRC ──► (RECOVERY)
                              │
                              ▼ 기동 선택 캐스케이드 (우선순위)
                    위치 위험(교차로) > ODD 위반 > fault클래스 기본값 > 안전망
```

- **MRM-commit 규칙**: MRM 진입 후 신호가 복구돼도 되돌리지 않고 **MRC까지 커밋** (flapping 대응).
- **Fail-safe 기본값**: 맥락 정보 부재 시 PROMPT_STOP. MRM 중 속도는 단조 비증가. `/cmd` 근거 staleness 시 제동.
- **독립 AEB가 항상 이긴다**: 어떤 기동이 선택됐든, 전방 접근 장애물이 감지되면 AEB 게이트가 최종 제동.

### Fault 클래스 → 기동 매핑 (조건부, ODD 의존)

| Fault | 기본 fallback |
| --- | --- |
| **센서 소실**(LiDAR) | 즉시 감속·정차 (jerk 제한) |
| **통신 소실**(원격/V2X) | 지연 정지: 차선 유지 후 안전정차지점에서 정지 |
| CONTROL_ACTUATOR / COMPUTE_POWER | EMERGENCY_STOP *(placeholder — 열거만, 런타임 미발생)* |
| LOCALIZATION_LOSS / PLANNING_FAILURE / MAP_MISMATCH / PREDICTION_FAILURE | PROMPT_STOP *(placeholder)* |

전체 cause×maneuver 매트릭스와 표준 매핑(UNECE R157 · SAE J3016 · ISO 21448 · ISO 26262)은 [`SAFETY_CASE.md`](SAFETY_CASE.md) 참고.

---

## 🚀 퀵스타트

```bash
# ── 합성 파이프라인만 (CARLA 불필요) ──
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --merge-install && source install/setup.bash
ros2 launch mrm_bringup pipeline_synthetic.launch.py

# ── 전체 스택 (live CARLA) ──
docker compose -f carla/docker-compose.yml up -d --wait   # headless CARLA (Blackwell 대응 포함)
colcon build --merge-install
colcon test --merge-install && colcon test-result --verbose   # 120 tests
ros2 launch mrm_bringup pipeline_behavior.launch.py
```

Go 모듈: `cd remote_ops && go test ./... -race` (5 패키지).

---

## 🛡️ "Safety-case mini-package" 프레이밍

단순 "시뮬레이터"가 아니라, 자동차 안전 엔지니어가 실제로 만드는 **문서 묶음의 미니 버전**을 지향한다. 표현 가드레일:

- ISO 26262 **"준수"** 주장 금지 → *"informed prototype"*.
- **ASIL을 지표로 쓰지 않음** (ASIL은 HARA에서 도출되는 것).
- **26262(하드웨어 오작동) vs SOTIF(성능 한계·트리거 조건)** 구분.
- 장애물 분류는 CARLA ground-truth 기반 **이상화된 오라클** — 인지 모델(YOLO 등)은 의도적 non-goal.
- 현장 사고는 익명화·추상화한 **인과 패턴**으로만 재현 (NDA 준수).

---

## ⚠️ 알려진 한계 (정직하게)

- 인지 스택 없음 — 장애물 분류는 시뮬레이터 오라클. 파라미터 튜닝은 의도적으로 보류.
- 완전한 횡방향 pull-over 플래너 없음 (bounded lateral creep-to-shoulder까지만).
- DEGRADED 상태의 continue-기동은 계산만 되고 MRM/MRC에서만 실행됨.
- AEB 사각: 근정지 ego + 순수 횡단 교차 — 선언된 non-goal.
- 후속: comms-on-CARLA 시나리오, 시작 게이트를 토픽 준비 기반으로 교체, `remote.command` ack 경로 구현-또는-제거.

---

## 📁 저장소 구조

```
carla-mrm-lab/
├── ros2_ws/src/
│   ├── mrm_msgs/            # Health, AdsMode, OddContext, MrmManeuver, CollisionRisk …
│   ├── mrm_safety_monitor/  # C++  · 헬스 모니터 (디바운스)
│   ├── mrm_mode_manager/    # C++  · 안전 FSM (실 ego 속도 stopped 판정)
│   ├── mrm_behavior/        # C++  · 순수 기동 선택 정책 + selector + odd.yaml
│   ├── mrm_arbiter/         # C++  · 기동별 프로파일 · staleness 가드
│   ├── mrm_aeb/             # C++  · 독립 AEB reflex + guard + aeb.yaml
│   ├── mrm_fault_injector/  # C++  · 토픽 DROP 주입
│   ├── mrm_carla_bridge/    # Py   · sync tick 소유 · odd/risk 발행 · brake-only 인가
│   ├── mrm_comms_bridge/    # Py   · FreshnessGate → /comms_heartbeat
│   ├── mrm_evaluator/       # Py   · 지표 + 판정 + rosbag2
│   └── mrm_bringup/         # launch 3종 + e2e 테스트 (synthetic/carla/behavior)
├── remote_ops/              # Go   · agent / mock backend / 순수 연결 FSM (stdlib-only)
├── carla/docker-compose.yml # headless CARLA 0.9.16 (tini·healthcheck·Blackwell 대응)
├── config/                  # YAML (임계값·프로파일·ODD 플래그)
├── SAFETY_CASE.md           # fault/cause 분류체계 · cause×maneuver 매트릭스 · 표준 매핑
└── docs/                    # 설계 스펙 · 마일스톤별 구현 계획
```

---

ISO 26262 / SOTIF-informed prototype · 개인 포트폴리오 · MIT License
