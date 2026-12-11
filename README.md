# Find Door — 문 위치와 상태를 기억하는 실내 지도

**로봇이 건물 안을 이동하며 문을 찾고, 지도에 위치와 열림·닫힘 상태를 기록하는 컴퓨터비전 과목 프로젝트입니다.**

2D LiDAR로 공간의 지도를 만들고, RGB-D 카메라로 문을 찾아 상태를 판단합니다.
문이 시야에서 사라져도 마지막으로 확인한 상태를 남기며, 다시 방문하면 새 관측으로 갱신합니다.
Gazebo에서 **SLAM 지도 기반 자율 탐색·복귀, 한 화면의 여러 문 추적, 주행 중 문 닫힘 대응**을 검증했습니다.
실물 로봇을 이용한 주행·깊이·지도 평가는 아직 수행하지 않았습니다.

[자율 탐색과 문 닫힘 시험 결과](#자율-탐색과-문-닫힘-시험) ·
[실행 방법](#자율-탐색문-닫힘-시험-재현) ·
[이전 재방문 시연](docs/door-revisit.md)

![복잡한 맵 자율 탐색과 복귀, 주행 중 문 닫힘에 따른 정지·복귀·재확인](docs/media/find-door-demo.gif)

*두 Gazebo 실행의 주행 로그를 최종 SLAM 지도 위에 재생한 27초 GIF입니다.
앞부분은 순환형 맵의 자율 탐색·복귀를, 뒷부분은 별도 맵에서 문이 닫힌 뒤 정지·복귀·재확인하는 과정을 보여 줍니다.
오른쪽의 카메라 화면은 각 단계에서 저장한 실제 시뮬레이션 캡처입니다.*

## 어떤 문제를 해결하나요?

일반적인 실내 지도만으로는 벽 사이의 공간이 출입구인지, 문이 열려 있는지 알기 어렵습니다.
Find Door는 공간 지도에 다음 정보를 더합니다.

- **문 위치:** 움직이는 문짝 대신 출입구의 고정 위치를 추정하고 문마다 ID를 부여합니다.
- **문 상태:** 문 주변의 벽 깊이와 문 안쪽 깊이를 비교하고, 여러 관측을 종합해 판단합니다.
- **관측 이력:** 지금 확인한 상태와 과거에 마지막으로 확인한 상태를 나누어 기록합니다.

LiDAR는 공간 구조와 로봇 위치 추정에, 카메라는 문 검출과 상태 판단에 사용합니다.
LiDAR만으로 문을 구분하는 방식은 아닙니다.

## 구현한 기능

| 기능 | 현재 구현과 확인 범위 |
|---|---|
| 실내 지도 생성 | 2D LiDAR와 `slam_toolbox`로 지도·로봇 위치 생성 |
| 문·출입구 검출 | 기존 YOLOE와 학습한 YOLO11 후보를 설정으로 선택 |
| 문 상태 판단 | RGB-D 깊이와 주변 벽 평면을 이용한 `open` / `closed` / `unknown` 판단, 시간 종합 |
| 문 위치·ID 관리 | RGB-D와 관측 시각 TF로 지도에 투영하고, 같은 화면에 나온 문도 별도 ID로 추적 |
| 마지막 확인 보존 | 현재 관측 유효성과 마지막 확정 상태·시각을 분리해 표시·저장 |
| 순찰·자율 탐색 | 사전 정의한 순찰에 더해 SLAM 지도에서 탐색 경계를 고르고, Nav2로 이동한 뒤 출발점으로 복귀 |
| 통과 판단·주행 대응 | 깊이 영상으로 유효 개구 폭을 추정하고, 통과 불가 문과 경로의 교차를 검사. 주행 중 문 닫힘 시험에서 접근을 중단하고 대체 목표로 복귀 |
| 재방문 갱신 | 시야 밖에서 바뀐 문을 다시 보고 같은 ID의 닫힘→열림→닫힘 갱신 |
| 결과 확인·저장 | RViz 마커, 문 지도 JSON 저장·복원, Gazebo·RViz 통합 녹화 |

반열림 45°와 완전 열림 90°는 모두 `open`으로 묶습니다. 통과 가능 여부는 추정한 유효 개구 폭으로 따로 판단합니다.

### 문을 보고 있지 않을 때

관측 유효 시간이 지나면 **현재 상태는 `unknown`, 관측 상태는 `stale`**로 바뀝니다.
이때 마지막으로 확인한 열림·닫힘과 확인 시각은 남습니다.
RViz에서는 오래된 관측을 옅은색으로 표시하고, 재방문 후 새 관측이 충분히 쌓이면 상태를 갱신합니다.

![재방문 종료 후 저장한 네 문 위치와 마지막 확인 상태](docs/images/door-revisit/final-map.png)

*저장된 지도와 문 위치로 만든 결과 그림입니다. 종료 시 마지막 확인은 `closed/open/open/closed`이며,
현재 관측은 네 문 모두 `unknown/stale`입니다. 옅은 색은 과거 확인 상태를 뜻합니다.
이 그림은 독립적인 지도 정확도 평가 결과가 아닙니다.*

## 처리 흐름

```mermaid
flowchart TD
    L["2D LiDAR와 odom TF"] --> S["slam_toolbox<br/>점유 지도·로봇 위치"]
    RGB["RGB 영상"] --> D["YOLOE 또는 YOLO11<br/>문·출입구 검출"]
    D --> P["RGB-D 투영과 깊이 분석"]
    R["정렬된 Depth와 CameraInfo"] --> P
    S -->|관측 시각 TF| P
    P --> M["문 지도<br/>위치·ID·상태·유효 개구 폭"]
    S --> F["관측 영역과 미탐색 영역의 경계 탐색"]
    F -->|이동 목표| N["Nav2 경로 계획·주행"]
    S -->|점유 지도| N
    N -->|계획 경로| G["경로와 통과 불가 문의 교차 확인"]
    M -->|문 위치·통과 여부| G
    G -->|교차 시 목표 취소| N
    S --> V["RViz2 지도 확인"]
    M --> V
    M --> J["문 지도 JSON 저장·복원"]
```

RGB·depth·CameraInfo를 동기화하고, 검출에 사용한 영상의 시각으로 TF를 조회합니다.
이번 Gazebo 시험의 odom은 시뮬레이터 pose 기반이며, 실물 휠 오도메트리나 IMU 융합 성능을 검증한 것은 아닙니다.
센서·토픽·좌표계의 상세 계약은 [아키텍처](docs/architecture.md)와 [문 ROS 연결](docs/door-ros.md)에 정리했습니다.

## 자율 탐색과 문 닫힘 시험

자율 탐색은 이동 가능한 경계 지점을 고르고, 도착한 지점에서 카메라 방향을 바꿔 주변을 관측합니다.
목표 수 상한에 닿거나 선택할 경계가 없어지면 Nav2에 출발점을 복귀 목표로 보냅니다.

| Gazebo 자율 탐색 장면 | 도달한 목표 | 바닥 탐색률 | 기준 문 위치 대응 | 미대응 문 ID | 출발점 복귀 오차 |
|---|---:|---:|---:|---:|---:|
| 순환형 복도 `loop` | 6개 | 75.4% | 3 / 4 | 0개 | 12.6 cm |
| 별도 검증 맵 `stress` | 6개 | 80.3% | 2 / 2 | 1개 | 8.7 cm |

바닥 탐색률은 시뮬레이션 기준 바닥 면적 가운데 점유 지도에서 자유 공간으로 기록한 비율입니다.
문 위치 대응은 기준 위치에서 0.45 m 이내에 등록된 문 ID를 기준으로 집계하며 상태 확인 성공과는 별개입니다.
순환형 복도에서는 기준 문 한 곳을 놓쳤고, 위치를 등록한 문 한 곳은 상태를 확정하지 못했습니다.

### 주행 중 문 닫힘에 대응한 순서

```mermaid
flowchart LR
    A["두 문 동시 관측<br/>열린 문의 유효 폭 1.14 m"] --> B["Nav2 접근 중<br/>Gazebo에서 문 닫기"]
    B --> C["통과 목표 중단<br/>문 앞 약 0.7 m에서 정지"]
    C --> D["출발점으로 복귀"]
    D --> E["같은 문 ID로<br/>닫힘 재확인"]
```

이 별도 시험에서 Nav2는 막힌 경로의 주행을 중단했습니다. 시험 도구는 출발점을 대체 목표로 보냈고,
로봇은 복귀 오차 7.8 cm로 돌아온 뒤 같은 문 ID의 상태를 `closed`로 확인했습니다.
문은 시험 도구가 Gazebo의 `set_pose`로 닫았으며, 복귀 오차는 시뮬레이션 odom 기준입니다.

## 실험에서 확인한 결과

아래는 개발 중 사용한 장면과 자료의 결과입니다. Gazebo와 실제 RGB 사진의 결과를 따로 기록했습니다.

| 실험 | 확인한 결과 | 근거 |
|---|---|---|
| 첫 문 검출 실험 | 문 상태·거리·관측각을 조합한 36조건, 108프레임 수집. 같은 RGB 중복을 제외하면 36장 | [조건별 결과](docs/door-experiment.md) |
| 마지막 상태 보존 후 순찰 | 14/14단계, odom 기준 9.246m 이동. 네 문 ID와 마지막 확인 상태를 저장 | [순찰 재시험](docs/door-last-observation.md) |
| 재방문 갱신 | 28/28단계, odom 기준 28.404m 이동. 같은 문에서 닫힘→열림→닫힘 갱신, 네 문 ID·고정 위치 유지 | [재방문 시험](docs/door-revisit.md) |

이 표의 순찰·재방문 수치는 사전 정의 경로를 사용한 GUI 녹화 실행 기준입니다.
[이전 재방문 GIF](docs/media/door-revisit.gif) · [보고서](https://www.notion.so/40df0ccb1ddb81a99149fc89ed8c96ab) ·
[재방문 검증 버전 v0.2.0-door-revisit.1](https://github.com/find-door/find-door/tree/v0.2.0-door-revisit.1)

### 검출 모델 비교

출입구 기준, confidence 0.1·대응 IoU 0.5 조건으로 비교했습니다.
TP는 기준 라벨에 대응한 검출, FP는 추가 검출, FN은 놓친 기준 라벨입니다.

| 평가 자료 | 기존 YOLOE TP / FP / FN | YOLO11 30 epoch | YOLO11 150 epoch |
|---|---|---|---|
| Gazebo 개발 사진 9장 — 사람 검수 라벨 | 4 / 0 / 5 | 4 / 7 / 5 | 8 / 2 / 1 |
| 실제 RGB 개발 검증 7장 — AI 라벨 | 1 / 0 / 2 | 2 / 2 / 1 | 1 / 4 / 2 |

YOLO11은 실제 RGB의 AI 라벨을 이용해 학습 32장·개발 검증 7장으로 실험했습니다.
독립 시험 세트는 확보하지 못했습니다. Gazebo에서는 검출이 개선됐지만 실제 사진에서는 오검출이 늘었습니다.
따라서 기본 검출기는 YOLOE로 유지하고, 위 순찰·재방문 시연에는 **YOLO11 150 epoch 출입구 후보를 선택**했습니다.
학습과 비교 조건은 [학습 자료 구성](docs/door-training-data.md), [학습 예산 비교](docs/door-yolo11-budget.md),
[실시간 후보 연결](docs/door-yolo11-live.md)을 참고하세요.

## 실행 환경과 재현

| 항목 | 사용 환경 |
|---|---|
| 운영체제·미들웨어 | Ubuntu 22.04, ROS 2 Humble |
| 시뮬레이터 | Gazebo Harmonic (`gz-sim 8`), `ros-humble-ros-gzharmonic` |
| 지도·주행·표시 | `slam_toolbox`, Nav2 (`nav2_bringup`), RViz2 |
| 영상 처리·검출 | Python, OpenCV, PyTorch·Ultralytics 기반 YOLOE / YOLO11 |
| 시뮬레이션 로봇 | 외부 `wf_gazebo` 오버레이의 JetAuto 모델·LiDAR·RGB-D 센서 |

**저장소를 clone하는 것만으로 전체 시연이 실행되지는 않습니다.**
외부 `wf_gazebo` 워크스페이스와 `recon-report` 가상환경, 검출 설정 및 학습 가중치가 필요합니다.
이 자산들은 저장소에 포함하지 않았습니다. 준비 방법은 [환경 설정](docs/setup.md),
모델 경로와 설정은 [YOLO11 실행 문서](docs/door-yolo11-live.md)에 정리했습니다.

### 빌드

외부 오버레이와 의존성을 준비한 뒤 저장소 루트에서 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source ~/worker_following_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 순찰·재방문 시험

아래 `/path/to/`는 준비한 외부 저장소와 검출 설정의 실제 절대 경로로 바꿉니다.
검출 설정은 학습한 출입구 가중치를 가리켜야 하며, 출력 폴더는 매번 새 경로를 사용합니다.
시험 도구가 Gazebo 서버·SLAM·문 검출·상태 노드를 함께 시작합니다.

```bash
export ROS_DOMAIN_ID=12 GZ_PARTITION=codex OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE=~/worker_following_ws/src/wf_gazebo/config/fastdds_bridge.xml

/usr/bin/python3 scripts/door_probe/patrol_check.py \
  --revisit --timeout 420 \
  --recon-root /path/to/recon-report \
  --detector-config /path/to/detector.json \
  --output experiments/door_probe/revisit-new-headless
```

위 명령은 화면 없이 실행합니다. `--revisit`을 빼면 최초 순찰만 수행합니다.
GUI와 통합 녹화는 별도 실행에 `--record`를 추가하며, Xephyr 등 [녹화 준비 조건](docs/door-patrol.md#재현)이 필요합니다.
같은 ROS 도메인에서 다른 시뮬레이션이나 ROS 테스트를 동시에 실행하지 않습니다.
실행 결과는 출력 폴더의 검사 요약·문 지도·관측 이력으로 확인합니다.

### 자율 탐색·문 닫힘 시험 재현

같은 환경에서 Nav2 의존성을 준비하고, 아래 명령을 한 번에 하나씩 실행합니다.
`stress` 맵을 자율 탐색하려면 첫 명령의 `--scenario loop`를 `--scenario stress`로 바꾸고 새 출력 경로를 지정합니다.

```bash
# 순환형 복도에서 탐색 목표를 최대 6곳까지 시도하고 출발점으로 복귀
/usr/bin/python3 scripts/door_probe/patrol_check.py \
  --scenario loop --nav2 --explore --max-frontiers 6 \
  --recon-root /path/to/recon-report \
  --detector-config /path/to/detector.json \
  --output experiments/door_probe/frontier-loop-new

# 별도 맵에서 문 닫힘, 통과 중단, 복귀, 같은 ID 재확인
/usr/bin/python3 scripts/door_probe/patrol_check.py \
  --scenario stress --nav2 --passage-test \
  --recon-root /path/to/recon-report \
  --detector-config /path/to/detector.json \
  --output experiments/door_probe/passage-stress-new
```

출력 폴더의 `check.json`에서 목표별 결과, 복귀 오차, 문 평가를 확인할 수 있습니다.
`history.json`에는 주행과 문 지도 이력이 남으며, 문 닫힘 시험은 단계별 카메라 이미지도 저장합니다.

## 저장소 안내

| 경로 | 역할 |
|---|---|
| [src/mapping_gazebo](src/mapping_gazebo/) | 문 실험·건물 순찰 world와 시뮬레이션 연결 |
| [src/mapping_slam](src/mapping_slam/) | LiDAR SLAM 설정과 Nav2 주행 launch |
| [src/mapping_semantic](src/mapping_semantic/) | 검출기 연결, RGB-D 투영, 문 상태·위치·ID·통과 폭·저장 |
| [scripts/door_probe](scripts/door_probe/) | 문 검출 평가, 순찰·재방문, 자율 탐색·문 닫힘 시험 |
| [scripts/demo](scripts/demo/) | Gazebo·RViz 화면 녹화와 통합 영상 구성 |
| [docs/data](docs/data/) · [docs/images](docs/images/) | 실험 요약 JSON과 검증 그림 |
| [docs/adr](docs/adr/README.md) | 인터페이스와 설계 결정 기록 |

기반 프로젝트의 매핑 평가·실물 준비·SLAM 분석 패키지도 함께 보존되어 있습니다.
문 기능의 상세 진행 기록은 [로드맵](docs/roadmap.md#find-door-과목-프로젝트)을 참고하세요.

## 남은 과제

- 다른 건물·문 재질·조명에서 사람 검수 라벨을 확보하고 독립 시험 세트로 평가하기
- 실제 로봇의 RGB-D·CameraInfo·TF를 수집해 문 위치와 상태 정확도 측정하기
- 문 후보가 보이는 방향에서 다시 관측하도록 경로를 고르고, 검출 누락·추가 ID·깊이 부족 줄이기
- 다른 건물에서 유효 개구 폭과 통과 판단을 비교하고, 복귀 외 대체 경로가 있는 장면에서 재계획 검증하기

## 연구과제와의 경계

기존 **Prometheus Mapping**의 LiDAR SLAM·ROS 센서 연결·RGB-D 투영 구조를 재사용했습니다.
이번 Find Door에서는 문 전용 실험 환경, 검출 모델 비교·학습, 깊이 기반 상태 판단,
문 위치·ID·마지막 확인 이력, SLAM/Nav2 자율 탐색·복귀, 문 닫힘 대응 검증을 추가했습니다.

외부 `wf_gazebo`의 로봇 모델과 센서 설정은 읽기 전용 오버레이로 사용합니다.
외부 모델·연구과제 비공개 자료·학습 가중치·대용량 원본은 이 저장소에서 배포하지 않습니다.
기존 `v0.1.0`은 기반 프로젝트의 이력이며, 문 기능의 단계별 결과는 `v0.2.0-door-*` 태그로 구분합니다.

브랜치·커밋·병합 규칙은 [CONTRIBUTING.md](CONTRIBUTING.md)를 따릅니다.
라이선스와 외부 자원의 재배포 범위는 🔍 미정입니다.
