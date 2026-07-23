<div align="center">

# 🚗 carla-mrm-lab

**차량 자율주행 Fail-Safe / 최소위험조치(MRM) 시뮬레이터**

주행 중 안전 관련 입력(LiDAR 신호 · 통신/원격운영 링크)이 끊겼을 때,
차량이 이를 **감지**하고 안전하게 **정지(MRM → MRC)**하기까지의 거동을
설계하고 **정량적으로 검증**하는 ROS 2 안전 파이프라인.

![status](https://img.shields.io/badge/status-M1%20complete-brightgreen)
![tests](https://img.shields.io/badge/tests-30%20passing-success)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20∩%20Jazzy-blue)
![lang](https://img.shields.io/badge/C%2B%2B17%20·%20Python%20·%20Go-informational)
![CARLA](https://img.shields.io/badge/CARLA-0.9.16-orange)
![license](https://img.shields.io/badge/license-MIT-lightgrey)

</div>

> [!IMPORTANT]
> **면책(Disclaimer).** 본 프로젝트는 **ISO 26262 / ISO 21448(SOTIF)의 개념을 참고한 프로토타입(informed prototype)**이며, 인증되거나 ASIL 등급이 부여된 안전 구현이 **아닙니다**. 시뮬레이션 결과는 실차 안전성의 증거가 될 수 없습니다.

---

## 왜 이 프로젝트인가

실내·실외 자율주행 **로봇**에서 **차량** 자율주행으로 넘어가는 엔지니어의 포트폴리오 사이드 프로젝트로, 세 가지를 동시에 노립니다.

- 🚙 **차량 도메인 채우기** — 업계 표준 시뮬레이터 CARLA + 차량 안전 프레이밍(ISO 26262/SOTIF, 정지거리, jerk, 차선유지).
- 🧩 **알고리즘 직접 구현** — fault 주입·감시·모드 판단·중재(arbitration) 로직을 밑바닥부터 구현(CARLA엔 이런 라이브러리가 없음) → 온전히 본인의 알고리즘 결과물.
- 🔁 **기존 경험의 번역** — 배달로봇 MRM/비상정지 이슈 분석 및 AEB 자동 원인분석(RCA) 시스템 경험을 **차량 도메인 언어로 재표현**.

---

## 🏗️ 아키텍처 — "inside-out"

가장 불안정한 의존성(CARLA)을 **맨 마지막**에 붙이고, 안전 로직은 CARLA 없이 먼저 완성·검증한다.

```
┌─ Layer 1: ROS 2 안전 파이프라인 (CARLA 무관 · 프로젝트의 핵심) ─────────────┐
│  sensor/heartbeat → [Fault Injector] → [Safety Monitor] → /health           │
│                                              │                              │
│                                     [ADS Mode Manager (FSM)] → /ads_mode     │
│                                              │                              │
│  nominal control ───────────────→ [Fallback Arbiter] → /cmd                 │
│                                              │                              │
│                                     [Evaluator] (rosbag2 기록 + 정량 판정)   │
│  ◄── 여기까지 합성 토픽/rosbag으로 완결·테스트 (CARLA 불필요)                 │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 2: CARLA 통합 (데이터 소스 + 구동) — 맨 마지막 연결 ──────────────────┐
│  CARLA 0.9.16 (호스트 네이티브) ↕ 네이티브 ROS 2 인터페이스 + Docker humble   │
└─────────────────────────────────────────────────────────────────────────────┘
┌─ Layer 3: Remote Ops / Agent (차량 ↔ 백엔드 세션) ──────────────────────────┐
│  [Remote Ops Agent (Go)] ──JSON-RPC──► [Mock Backend]                       │
│  연결 상태머신 · 하트비트 · 재연결 → link-health를 /comms_heartbeat로 발행    │
│  백엔드/링크 차단 = 현실적인 통신 소실 fault                                  │
└─────────────────────────────────────────────────────────────────────────────┘
```

**설계 포인트 — 상태머신이 둘이다.** 온보드 **안전 결정 FSM**(Layer 1, 결정론적 C++)과, 세션/프로토콜만 다루는 **Agent 연결 FSM**(Layer 3, Go)을 **분리하되 연결**한다. Agent는 안전 결정을 하지 않고 링크 헬스만 파이프라인에 공급한다 — "통신 미들웨어 상태"와 "안전 결정 상태"의 책임 분리.

---

## 📊 진행 현황

| 마일스톤 | 내용 | 상태 |
|---|---|---|
| **M0** | 환경 스모크 (CARLA 구동 · Docker humble · rviz2 토픽) | ⬜ 예정 |
| **M1** | **Layer 1 안전 파이프라인** (합성 토픽 기반, TDD) | ✅ **완료** |
| **M2** | Layer 3 — Go Remote Ops Agent + mock backend (JSON-RPC) | ⬜ 예정 |
| **M3** | CARLA 통합 — 시나리오 2종 e2e | ⬜ 예정 |
| **M4** | Evaluator 리포트·플롯 + 도메인 브리지 문서 | ⬜ 예정 |

> **M1 완료** — ROS 2 패키지 6개 + bringup, **30 tests / 0 failures**.
> e2e: 실제 노드 6개를 띄운 launch 테스트에서 `정상 주행 → LiDAR 신호 드롭 → NOMINAL→MRM 전이 → 감속 개입 → report.json 판정("정당한 트립")` 전 과정을 검증.

---

## 🧱 구성 요소 (Layer 1, M1 구현 완료)

| 노드 | 책임 | 입력 → 출력 | 언어 |
|---|---|---|---|
| **Fault Injector** | 정상 통과, 명령 시 토픽 드롭(DROP) | `/carla/lidar`,`/carla/comms_heartbeat` → `/lidar`,`/comms_heartbeat` | C++ |
| **Safety Monitor** | 센서/하트비트 헬스체크 (타임아웃 + N연속 누락 **디바운스**) | `/lidar`,`/comms_heartbeat` → `/health` | C++ |
| **ADS Mode Manager** | 안전 FSM 상태 전이 + fault클래스별 fallback 매핑 | `/health` → `/ads_mode` | C++ |
| **Fallback Arbiter** | NOMINAL이면 통과, 아니면 fallback 프로파일로 개입(중재) | `/ads_mode` + nominal → `/cmd` | C++ |
| **Evaluator** | 에피소드 rosbag2(`.db3`) 기록 + 정량 지표 + MRM 트립 정당성 판정 | 전 토픽 → `report.json` | Python |

> **순수 결정 클래스(ROS 무관) + 얇은 노드 래퍼** 패턴 — 안전 판단 로직은 ROS 없이 단위테스트(<100ms)로 검증된다.

---

## 🔀 안전 상태 머신

```
NOMINAL ──suspect──► DEGRADED ──recover──► NOMINAL
   │                    │
   └───────lost─────────┴──► MRM ──stopped──► MRC ──► (RECOVERY)
```

- **MRM-commit 규칙**: 일단 MRM에 진입하면 신호가 복구돼도 되돌리지 않고 **MRC(안전 정지)까지 커밋**한다. 신호가 깜빡여도(flapping) 안전 조치를 반복 중단하지 않기 위함.
- **Fail-safe 기본값**: `/cmd` 근거가 도착하기 전엔 "정지"로 간주하지 않는다(데이터 부재 시 보수적).

### Fault 클래스별 fallback 차등 (차량 도메인 통찰)

| Fault | 인지 가능? | 기본 fallback (ODD 의존) |
|---|---|---|
| **센서 소실**(LiDAR) | ✕ | 즉시 감속·정차 (jerk 제한) |
| **통신 소실**(원격/V2X) | ○ (ODD가 비필수일 때) | **지연 정지**: 차선 유지하며 다음 안전정차지점까지 진행 후 정지 |

> ⚠️ 이 매핑은 **보편 규칙이 아니라 조건부**다. 남은 센싱 이중화 + ODD에 따라 결정되며, 통신이 안전관련 ODD(예: V2X 필수 교차로)라면 통신 소실도 즉시 MRM을 유발할 수 있다.

---

## 🚀 퀵스타트 (M1, 네이티브 Jazzy)

> 현재 M1은 CARLA·Go 없이 돌아갑니다. (CARLA/Docker humble 경로는 M3에서 붙습니다.)

```bash
# ROS 2 Jazzy 환경에서 (이 워크스페이스는 --merge-install 필수)
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source install/setup.bash

# 전체 테스트 (30 tests)
colcon test --merge-install && colcon test-result --verbose

# e2e 파이프라인 실행 (합성 소스 + 안전 파이프라인)
ros2 launch mrm_bringup pipeline_synthetic.launch.py
```

---

## 🛡️ "Safety-case mini-package" 프레이밍

단순 "시뮬레이터"가 아니라, 자동차 안전 엔지니어가 실제로 만드는 **문서 묶음의 미니 버전**을 지향한다. 표현 가드레일:

- ISO 26262 **"준수"** 주장 금지 → *"informed prototype"*.
- **ASIL을 지표로 쓰지 않음** (ASIL은 HARA에서 도출되는 것).
- **26262(하드웨어 오작동) vs SOTIF(성능 한계·트리거 조건)** 구분.
- 현장 사고는 익명화·추상화한 **인과 패턴**으로만 재현 (NDA 준수).

---

## ⚠️ 알려진 한계 (M1 경계 · M2/M3에서 보강)

정직하게 남긴 fail-safe 경계 — 포트폴리오 관점에서 "무엇을 아직 안 했고 왜인지" 아는 것이 중요하다.

- `vehicle_stopped`이 실측 odometry가 아닌 **명령값(`/cmd`) 기반** → M3(CARLA)에서 실제 속도 피드백으로 대체.
- Arbiter에 `/ads_mode` **liveness 워치독 부재** → mode-manager 정지 시 fails-open. M2에서 staleness→정지 가드 추가.

---

## 📁 저장소 구조

```
carla-mrm-lab/
├── ros2_ws/src/
│   ├── mrm_msgs/            # 인터페이스 (Health, AdsMode, InjectCmd, Heartbeat)
│   ├── mrm_safety_monitor/  # C++  · 헬스 모니터 (디바운스)
│   ├── mrm_mode_manager/    # C++  · 안전 FSM
│   ├── mrm_arbiter/         # C++  · jerk-limited fallback 중재
│   ├── mrm_fault_injector/  # C++  · 토픽 DROP 주입
│   └── mrm_evaluator/       # Py   · 지표 + rosbag2 기록
│   └── mrm_bringup/         # 합성 소스 + launch + e2e 테스트
├── config/                  # YAML (임계값·프로파일·ODD 플래그)
└── docs/                    # 설계 스펙 · 구현 계획
```

---

## 📚 문서

- **설계 스펙**: [`docs/superpowers/specs/2026-07-22-carla-mrm-lab-design.md`](docs/superpowers/specs/2026-07-22-carla-mrm-lab-design.md)
- **M1 구현 계획**: [`docs/superpowers/plans/2026-07-22-m1-safety-pipeline.md`](docs/superpowers/plans/2026-07-22-m1-safety-pipeline.md)

<div align="center">
<sub>ISO 26262 / SOTIF-informed prototype · 개인 포트폴리오 · MIT License</sub>
</div>
