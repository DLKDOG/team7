# 🛠️ Isaac Sim 핑키프로(Pinky Pro) 2대 바닥(Ground) 구현 매뉴얼

> 💡 **개요**
> 이 문서는 핑크랩(PinkLAB) 공식 GitHub(`pinklab-art/pinky_pro`)의 ROS 2 URDF 모델을 가져와, 기존 `assets/team7_1116.usd`에서 **테이블과 E0509 로봇팔을 제거하고 바닥(`GroundPlane`, `Z = 0.0m`) 위에 기존의 큐브 6개와 골대 3쌍을 그대로 내려놓은 뒤**, **핑키프로(Pinky Pro) 2대**를 구현·제어하는 상세 매뉴얼입니다.

---

## 📂 사전 준비된 에셋 파일 (`projects/team7_project/assets/`)

바로 실습할 수 있도록 아래 파일들을 이미 생성·변환해 두었습니다.

1. **`assets/pinky_pro.urdf`**: 공식 GitHub(`pinklab-art/pinky_pro`)의 `xacro`를 빌드하여 메쉬 경로(`package://`)를 로컬 절대경로로 치환 완료한 Isaac Sim 전용 URDF 파일
2. **`assets/team7_ground_arena.usd`**: 원본 `team7_1116.usd`에서 테이블(`/World/Table`), 받침판(`/World/Bottom`), 로봇팔(`/World/e0509`), 기존 그래프(`/World/ActionGraph`)를 모두 삭제하고 **골대 6개(`Z = 0.0m`)와 큐브 6개(`Z = 0.02m`)를 바닥 위로 내려둔 씬 파일** *(원본 `team7_1116.usd`는 백업용으로 보존)*

---

## 1단계: 공식 GitHub에서 핑키프로 URDF 확보 및 변환 (참고용)

> ✅ 이미 `assets/pinky_pro.urdf`가 생성되어 있으므로, 다른 팀원 PC에서 처음부터 세팅할 때만 아래 명령어를 실행하면 됩니다.

```bash
# 1. 공식 pinky_pro 저장소 클론
cd ~/ros2_ws/src
git clone https://github.com/pinklab-art/pinky_pro.git

# 2. pinky_description 패키지 빌드
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pinky_description --base-paths src/pinky_pro/pinky_description --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash

# 3. xacro -> URDF 변환 및 메쉬 절대경로 치환
/opt/ros/jazzy/bin/xacro ~/ros2_ws/src/pinky_pro/pinky_description/urdf/robot.urdf.xacro \
  | sed 's|package://pinky_description|/home/blk/ros2_ws/src/pinky_pro/pinky_description|g' \
  > ~/ros2_ws/projects/team7_project/assets/pinky_pro.urdf
```

### 핑키프로 URDF 핵심 물리 제원 (`pinky.urdf.xacro` & `pinky_gz.urdf.xacro` 기준)

| 항목 | 값 / 이름 | 비고 |
| :--- | :--- | :--- |
| **차체 크기 / 질량** | 약 `0.09m × 0.105m(바퀴포함) × 0.125m(라이다포함)` / `0.8 kg` | 소형 차동 구동 모바일 로봇 |
| **구동 바퀴 조인트** | `l_wheel_joint`, `r_wheel_joint` | 좌/우 메인 바퀴 (Velocity 제어) |
| **바퀴 반지름 (`wheel_radius`)** | **`0.028 m`** (28 mm) | 제어기 역기구학 필수 입력값 |
| **바퀴 간격 (`wheel_separation`)** | **`0.0961 m`** (96.1 mm) | 좌우 타이어 접지 중심 간 거리 |
| **보조 바퀴 (Caster)** | `caster_rotate_joint`, `caster_wheel_joint` | 후방 캐스터 (**반드시 무동력 자유 회전 설정**) |
| **온보드 센서 링크** | `rplidar_link` (2D LiDAR), `front_camera_link` (8° 하향 카메라) | 자율주행/큐브 인식용 센서 프레임 |

---

## 2단계: 바닥(`GroundPlane`) 경기장 세팅 (테이블·로봇팔 제거)

### 방법 1: 변환 완료된 `team7_ground_arena.usd` 바로 열기 (권장 ⚡)
1. 터미널에서 Isaac Sim을 실행합니다.
   ```bash
   cd ~/isaacsim && ./isaac-sim.sh --/rtx/ecoMode/enabled=true --/rtx/pathtracing/enabled=false
   ```
2. **`File → Open`**에서 아래 파일을 열면 이미 테이블과 E0509가 제거되고 바닥에 큐브·골대가 놓여 있습니다.
   * `/home/blk/ros2_ws/projects/team7_project/assets/team7_ground_arena.usd`

### 방법 2: 원본 `team7_1116.usd`에서 직접 수동으로 수정할 경우
원본에서 직접 지우실 때는 **큐브와 골대가 공중(`Z=0.78m`)에 떠 있다가 Play 시 추락해 넘어지는 현상**을 막기 위해 높이(`Z`)까지 반드시 내려주어야 합니다.
1. 우측 **Stage** 창에서 아래 4개 Prim을 선택해 **Delete** 합니다.
   * 🗑️ `/World/Table` (작업대 테이블 및 스탠드)
   * 🗑️ `/World/Bottom` (E0509 하단 금속 받침판 — 안 지우면 허공에 떠 있음)
   * 🗑️ `/World/e0509` (두산 로봇팔)
   * 🗑️ `/World/ActionGraph` (기존 E0509용 ROS 2 관절 그래프)
2. 골대 기둥 6개(`yellow_goal_1,2`, `red_goal_1,2`, `blue_goal_1,2`)를 모두 선택하고 **Transform → Translate Z**를 `0.78`에서 **`0.0`**으로 변경합니다.
3. 큐브 6개(`red_cube_1,2`, `blue_cube_1,2`, `yellow_cube_1,2`)를 모두 선택하고 **Transform → Translate Z**를 `0.80`에서 **`0.02`** *(40mm 큐브의 반높이)*로 변경합니다.

> ⚠️ **골대 폭 조절 팁 (아이디어별 주의사항)**
> * **아이디어 1 (큐브 골대에 밀어 넣기):** 기존 골대 간격(기둥 중심 거리 `0.10m`, 안쪽 통과 폭 `0.06m`) 그대로 사용해도 `0.04m` 큐브가 통과합니다.
> * **아이디어 2 (스키 슬라롬 - 로봇이 직접 골대 통과):** 핑키프로 차체 폭이 약 **`0.105m` (10.5cm)** 이므로, 기둥 두 개 사이 간격을 최소 **`0.20m ~ 0.25m` (20~25cm)** 로 넓혀 배치해야 로봇 본체가 기둥을 치지 않고 통과할 수 있습니다!

---

## 3단계: Isaac Sim에 핑키프로 URDF 임포트 (가장 중요 ⭐)

모바일 로봇은 매니퓰레이터(E0509)와 달리 **베이스가 바닥에 고정되면 안 되며, 구동 바퀴는 속도 제어(`Velocity`), 캐스터 바퀴는 자유 회전**이어야 정상 주행합니다.

### 3.1 URDF Importer 실행 및 필수 옵션
1. 상단 메뉴 **`File → Import`** 클릭 후 아래 파일을 선택합니다.
   * `/home/blk/ros2_ws/projects/team7_project/assets/pinky_pro.urdf`
2. 우측 **Import Options (URDF Importer)** 창에서 아래 항목을 반드시 확인합니다.

| 옵션 항목 | 필수 설정값 | 이유 (실수 방지) |
| :--- | :--- | :--- |
| **Model** | `Create in Stage` 선택 | 현재 열어둔 바닥 경기장 스테이지 안에 바로 생성 |
| **Fix Base Link** | ❌ **체크 해제 (Unchecked)** | **체크되어 있으면 로봇이 바닥에 못 박혀 바퀴만 헛돌고 전진 불가!** |
| **Merge Fixed Joints** | ❌ **체크 해제** (권장) | 해제해야 `front_camera_link`, `rplidar_link` 센서 위치가 보존됨 |
| **Self Collision** | ❌ **체크 해제** | 바퀴-차체 간 불필요한 내부 메쉬 간섭 방지 |
| **Joint Configuration → Drive Type** | **`Velocity`** | 모바일 로봇 바퀴는 각속도(Velocity) 명령으로 구동 |

3. **`Import`** 버튼을 클릭하면 `/World/pinky`가 바닥 원점 `(0, 0, 0)`에 생성됩니다.

### 3.2 바퀴 및 캐스터 조인트 물리 파라미터 확인
Stage 창에서 `/World/pinky` 하위의 조인트 4개를 찾아 **Property → Physics → Angular Drive**를 확인합니다 *(아래 4단계의 파이썬 스크립트를 실행하면 코드로도 자동 설정됩니다)*.

1. **좌/우 구동 바퀴 (`l_wheel_joint`, `r_wheel_joint`)**
   * `Target Type`: **`Velocity`**
   * `Stiffness`: **`0.0`** *(0이 아니면 바퀴가 제자리 각도로 되돌아가려 해서 주행 불가)*
   * `Damping`: **`1000.0`**
   * `Max Force`: **`10.0`**
2. **후방 캐스터 (`caster_rotate_joint`, `caster_wheel_joint`)**
   * `Stiffness`: **`0.0`**
   * `Damping`: **`0.0`** *(0이 아니면 보조바퀴가 잠겨 회전 시 차체가 끌리거나 들림)*

### 3.3 바닥 위에 핑키프로 2대 배치 (`/World/pinky1`, `/World/pinky2`)
바닥(`GroundPlane`)이 넓기 때문에 테이블 위보다 훨씬 여유롭게 경기장을 쓸 수 있습니다.

1. `/World/pinky`의 이름을 **`/World/pinky1`**으로 변경(Rename)합니다.
2. `/World/pinky1`의 **Transform**을 설정합니다:
   * **Translate:** `X = -0.20`, `Y = -0.30`, **`Z = 0.005`** *(바닥 `0.0m` 위 5mm에서 자연 안착)*
   * **Rotate ZYX:** `(0, 0, 90)` *(+Y 방향 큐브/골대를 정면으로 바라보게 회전)*
3. `/World/pinky1`을 우클릭 → **`Duplicate`**하여 **`/World/pinky2`**를 생성합니다:
   * **Translate:** `X = 0.20`, `Y = -0.30`, **`Z = 0.005`**
   * **Rotate ZYX:** `(0, 0, 90)`
4. 좌측 **`Play (▶)`** 버튼을 눌러 두 로봇과 큐브·골대가 바닥 위에서 흔들림 없이 안착하는지 확인한 뒤 **`Stop (■)`** 하고 **`Ctrl + S`**로 저장합니다.

---

## 4단계: 핑키프로 2대 주행 및 센서/ROS 2 연동

### 방법 A: Script Editor용 정밀 컨트롤러 실행 (`scripts/pinky_controller.py`)

`team9`의 `PrecisionE0509Controller` 구조를 계승하여 만든 **`scripts/pinky_controller.py`** 파일이 프로젝트 폴더에 준비되어 있습니다.

* **실행 방법:**
  1. Isaac Sim 상단 메뉴 **`Window → Script Editor`** 열기
  2. Script Editor 상단의 **`File → Open`** 클릭 후 아래 파일 선택:
     * `/home/blk/ros2_ws/projects/team7_project/scripts/pinky_controller.py`
  3. **`Run (Ctrl + Enter)`** 클릭!

* **자동 처리 및 주요 기능:**
  * **유령 객체 청소 (`purge_ghost_objects_from_scene`)** 및 중복 실행 시 이전 구독 자동 해제
  * **`Fix Base Link` 실수 자동 복구:** 임포트할 때 `Fix Base Link`가 켜져 있어 `/World/pinky/root_joint`가 바닥에 고정되어 있더라도 자동으로 고정 조인트를 끄고 `base_footprint`를 모바일 루트로 전환
  * **구동 바퀴(`Stiffness=0, Damping=1000`) & 캐스터(`Stiffness=0, Damping=0`) 게인 자동 튜닝**
  * **원클릭 유틸리티:**
    * **`[+ 2호기 복제 & 출발선 배치]`**: 씬에 1대(`/World/pinky`)만 있어도 클릭 한 번에 `/World/pinky2`를 복제하고 2대를 출발선(`Y = -0.25m`, `+Y` 방향)에 나란히 정렬
    * **`[큐브·골대·로봇 리셋]`**: 테스트 중 흩어진 큐브 6개와 넘어진 골대 6개를 바닥 정위치로 즉시 복구
  * **3가지 조종 모드 동시 지원:**
    1. **연속 슬라이더:** 선속도 `v (m/s)`, 각속도 `w (deg/s)` 정밀 제어
    2. **스텝 주행 (‘짧게 밀고 다시 보기’):** `짧게 밀기 (0.5s)`, `좌/우 15°·90°` 클릭 후 자동 Active Braking 정지
    3. **키보드 2인 동시 조종:** 1호기 **`W/A/S/D`**, 2호기 **`I/J/K/L`**, 전체 급정지 **`Space`**

---

### 방법 B: ROS 2 Bridge (OmniGraph)로 `/pinky1/cmd_vel`, `/pinky2/cmd_vel` 연동

ROS 2 자율주행/강화학습 노드와 연결하려면 Action Graph를 구성합니다. *(사전에 `Window → Extensions`에서 `isaacsim.ros2.bridge` 활성화 확인)*

1. **`Window → Graph Editors → Action Graph`** → **`New Action Graph`** 생성 (`/World/PinkyROS2Graph`)
2. 각 로봇(`pinky1`, `pinky2`)에 대해 아래 노드를 연결합니다:
   * **`On Playback Tick`** → `ROS2 Subscribe Twist`, `Differential Controller`, `Articulation Controller`의 `Exec In` 연결
   * **`ROS2 Context`** → `Domain ID` 설정 후 연결
   * **`ROS2 Subscribe Twist`**
     * `nodeNamespace`: `"pinky1"` *(2호기는 `"pinky2"`)*
     * `topicName`: `"cmd_vel"`
   * **`Break 3-Vector` (2개)**
     * `linearVelocity`의 `X` → `Differential Controller`의 `desiredLinearVelocity`
     * `angularVelocity`의 `Z` → `Differential Controller`의 `desiredAngularVelocity`
   * **`Differential Controller`**
     * `wheelRadius`: **`0.028`**
     * `wheelDistance`: **`0.0961`**
     * `maxLinearSpeed`: `0.5`, `maxAngularSpeed`: `3.0`
   * **`Articulation Controller`**
     * `targetPrim`: `/World/pinky1` *(또는 Articulation Root가 걸린 하위 링크 확인)*
     * `jointNames`: `["l_wheel_joint", "r_wheel_joint"]`
     * `Differential Controller`의 `velocityCommand` → `Articulation Controller`의 `velocityCommand` 연결
3. 터미널에서 주행 명령 발행 테스트:
   ```bash
   ros2 topic pub /pinky1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}" -r 10
   ```

---

## 5단계: 온보드 카메라·LiDAR 부착 및 전면 범퍼(Pusher) 추가 팁

1. **온보드 카메라 부착 (`front_camera_link`)**
   * Stage 창에서 `/World/pinky1/.../front_camera_link`를 우클릭 → **`Create → Camera`**를 생성하면 실제 핑키프로처럼 전방 하향(`8°`) 시점의 RGB 영상을 얻을 수 있습니다.
2. **2D LiDAR 부착 (`rplidar_link`)**
   * 상단 메뉴 **`Create → Isaac → Sensors → PhysX Lidar → Rotating`** (또는 RTX Lidar 2D 프로필)을 생성한 뒤 `/World/pinky1/.../rplidar_link` 하위로 드래그하여 넣으면 바닥 위의 골대 기둥(폴대) 2개 위치를 `/scan`처럼 정확히 감지할 수 있습니다.
3. **큐브 직진 밀기용 평면 범퍼(`front_pusher`) 부착 (아이디어 1 추천)**
   * 핑키프로 전면이 곡면이라 40mm 큐브를 밀 때 옆으로 빗나갈 수 있습니다.
   * `/World/pinky1/base_link` 하위에 **`Create → Mesh → Cube`** 생성 → `Scale: (0.01, 0.08, 0.03)`, `Translate: (0.048, 0.0, -0.005)` 설정 후 **`Add → Physics → Collider`**를 부여하면 큐브 축구 시 드리블 안정성이 크게 올라갑니다.
