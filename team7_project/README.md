# Team 7 Project - Pinky Pro Dual Robot Simulation (Isaac Sim & ROS 2)

## 1. ROS 2 패키지 설치 명령어 (`src/pinky_pro`)

팀원 각자 PC 터미널에서 아래 명령어를 순서대로 실행하여 공식 `pinky_pro` 패키지를 클론하고 빌드합니다.

```bash
# 1. 공식 핑키프로 ROS 2 저장소 클론
cd ~/ros2_ws/src
git clone https://github.com/pinklab-art/pinky_pro.git

# 2. 필수 패키지(URDF 및 인터페이스) 빌드
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pinky_description pinky_interfaces --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

# 3. 환경 변수 적용
source ~/ros2_ws/install/setup.bash
```

> *(참고) 향후 `pinky_pro` 내의 모든 패키지(Nav2, Bringup 등)를 전체 빌드할 경우 아래 의존성 설치 후 빌드하세요:*
> ```bash
> cd ~/ros2_ws
> rosdep install --from-paths src/pinky_pro --ignore-src -r -y
> colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
> ```

---

## 2. `ros2_ws` 루트 기준 폴더 구조 (`team7_project.zip` 압축 해제 위치)

공유받은 `team7_project.zip` 파일은 반드시 **`~/ros2_ws/projects/team7_project`** 경로가 되도록 압축을 해제합니다.  
*(주의: `assets/pinky_pro/` 폴더가 함께 있어야 Isaac Sim에서 핑키프로 3D 메쉬와 물리가 정상 로드됩니다.)*

```text
ros2_ws/                                      # 워크스페이스 루트 (~/ros2_ws)
├── src/
│   └── pinky_pro/                            # [1번 명령어로 git clone 한 공식 패키지]
│       ├── pinky_description/
│       ├── pinky_interfaces/
│       └── ...
└── projects/
    └── team7_project/                        # [공유받은 zip 압축 해제 폴더]
        ├── README.md                         # 팀원 세팅 및 실행 가이드 (본 문서)
        ├── pinky_pro_project_ideas.md        # 팀 과제 아이디어 기획안 (큐브 축구 / 스키 슬라롬)
        ├── isaac_sim_pinky_pro_manual.md     # Isaac Sim 핑키프로 구축 상세 매뉴얼
        ├── assets/
        │   ├── team7_ground_arena.usd        # ★ 메인 시뮬레이션 씬 (바닥 Z=0, 큐브 6개, 골대 3쌍, 핑키프로)
        │   ├── pinky_pro/                    # ★ 필수! 핑키프로 USD 메쉬 및 물리 설정 폴더 (상대경로 참조됨)
        │   │   ├── pinky_pro.usd
        │   │   └── configuration/
        │   │       ├── pinky_pro_base.usd
        │   │       ├── pinky_pro_physics.usd
        │   │       ├── pinky_pro_robot.usd
        │   │       └── pinky_pro_sensor.usd
        │   ├── pinky_pro.urdf                # 변환 완료된 URDF 원본
        │   └── team7_1116.usd                # (백업용) 기존 테이블 버전 원본 USD
        └── scripts/
            └── pinky_controller.py           # ★ 핑키프로 1~2대 정밀 주행 컨트롤러 (Script Editor용)
```

---

## 3. Isaac Sim 및 Controller (`pinky_controller.py`) 실행 방법

### Step 1. Isaac Sim 실행 및 경기장 씬 열기
1. 터미널에서 Isaac Sim을 실행합니다.
   ```bash
   cd ~/isaacsim && ./isaac-sim.sh --/rtx/ecoMode/enabled=true --/rtx/pathtracing/enabled=false
   ```
2. Isaac Sim 상단 메뉴 **`File → Open`** 클릭 후 아래 파일을 엽니다.
   * `~/ros2_ws/projects/team7_project/assets/team7_ground_arena.usd`

### Step 2. `pinky_controller.py` 로드 및 실행
1. Isaac Sim 상단 메뉴에서 **`Window → Script Editor`**를 클릭해 스크립트 창을 엽니다.
2. Script Editor 상단 메뉴 **`File → Open`**을 클릭하고 아래 파일을 선택합니다.
   * `~/ros2_ws/projects/team7_project/scripts/pinky_controller.py`
3. Script Editor 하단(또는 상단 툴바)의 **`Run`** 버튼 클릭 (단축키: **`Ctrl + Enter`**)
   * 실행 즉시 물리 고정 해제(`FixBase Repair`), 바퀴/캐스터 게인 튜닝, 시뮬레이션 `Play`가 자동 수행되며 **`Pinky Pro Precision Controller (Team 7)`** UI 창이 뜹니다.

### Step 3. 조작 방법 요약
* **상단 유틸리티 버튼**
  * **`+ Clone Bot 2 & Align`**: 씬에 1대만 있을 경우 2호기(`/World/pinky2`)를 자동 복제하고 1·2호기를 출발선에 나란히 정렬
  * **`Reset Arena & Bots`**: 테스트 중 흩어진 큐브 6개, 넘어진 골대 6개, 로봇 위치를 초기 상태로 즉시 복구
  * **`STOP ALL (Space)`**: 모든 로봇 즉시 정지
* **실시간 키보드 조종 (`Enable Keyboard` 체크 시)**
  * **1호기 (`Bot 1`):** `W`(전진) / `S`(후진) / `A`(좌회전) / `D`(우회전)
  * **2호기 (`Bot 2`):** `I`(전진) / `K`(후진) / `J`(좌회전) / `L`(우회전)
  * **전체 급정지:** `Space`
* **정밀 슬라이더 & 스텝 주행 버튼**
  * **`Linear v (m/s)` / `Angular w (deg/s)`**: 연속 속도 슬라이더 제어
  * **`Short Push (0.5s)`**: 큐브를 짧게 밀고 자동 브레이크 정지 (‘밀고 다시 보기’ 테스트용)
  * **`Left 90 / 15`, `Right 15 / 90`, `STOP (Brake)`**: 각도별 스텝 회전 및 개별 정지
