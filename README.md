# Dofbot_Gemma3 — 음성 주문 기반 로봇팔 픽업 시스템

> DOFBOT 6축 매니퓰레이터 × YOLO 객체 인식 × Gemma3 LLM 음성 주문 처리 (ROS 2)

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![LLM](https://img.shields.io/badge/LLM-Gemma3%20(Ollama)-000000)
![Vision](https://img.shields.io/badge/Vision-YOLO%20(Ultralytics)-00FFFF)

DOFBOT 6축 매니퓰레이터를 ROS 2로 제어하고, **YOLO**(객체 인식)와 **LLM**(음성 주문 처리)을 연계해
"음성으로 주문 → LLM이 주문 파싱 → 카메라로 메뉴 블록 인식 → 역기구학으로 집기 동작" 흐름을 구현한 워크스페이스입니다.

이 프로젝트는 **PC**(인식·LLM·역기구학 계산)와 **DOFBOT 로봇 보드**(카메라·관절 구동)의 **두 장비로 분산 실행**됩니다.
각 장비에 설치하는 패키지와 의존성이 다르므로, 아래 표/설치 항목을 장비별로 구분해서 따라가세요.

- `pc/` 폴더 → **데스크톱 PC**에 설치 (YOLO 인식 + LLM + 음성 + 역기구학)
- `robot/` 폴더 → **DOFBOT 로봇 보드**에 설치 (액션 서버 + 카메라 + 하드웨어 I2C 구동)

> 동작 검증 환경: **ROS 2 Jazzy / Ubuntu / Python 3.12**

> 📦 **저장소에서 제외된 항목**: 가상환경(`.venv/`), 파이썬 캐시(`__pycache__/`),
> colcon/패키지 빌드 산출물(`build/`, `*.egg-info/`)은 `.gitignore`로 제외되어 있습니다.
> 클론 후 [2장](#2-사전-준비-prerequisites)의 설치 절차를 따라 각 장비에서 직접 환경을 구성하세요.

---

## 1. 워크스페이스 구성

```
dofbot_ws/
├── README.md          ← 이 문서
├── pc/                ← 데스크톱 PC에 설치
│   └── src/
│       ├── interface_pkg   # (ament_cmake) 공용 인터페이스: srv / msg / action
│       ├── control_pkg     # (ament_python) 역기구학 액션 클라이언트(테스트용)
│       ├── dofbot_pkg      # (ament_python) YOLO 인식 + 주문 처리 + 음성 STT
│       ├── llm_pkg         # (ament_python) LLM(Gemma3) 주문 처리 서비스 서버
│       └── yolo_model/     # 학습된 YOLO 가중치 (block_model.pt)
└── robot/             ← DOFBOT 로봇 보드에 설치
    └── src/
        ├── interface_pkg   # (ament_cmake) 공용 인터페이스 (PC와 동일 정의)
        ├── control_pkg     # (ament_python) dof6_action 액션 서버 + 하드웨어 구동
        └── 0.py_install/   # DOFBOT 하드웨어 제어용 Arm_Lib(I2C/smbus) 설치 소스
```

### 장비별 패키지 / 노드

| 실제 장비 | 사용 폴더 | 설치 패키지 | 주요 노드 / 산출물 |
|-----------|-----------|-------------|--------------------|
| **데스크톱 PC** | `pc/src` | `interface_pkg`, `control_pkg`, `dofbot_pkg`, `llm_pkg` | `order`(YOLO 인식 + IK + 액션 클라이언트), `prompt`(음성 STT 주문 클라이언트), `llm_server`(LLM/Gemma3 서비스), `control_client`(IK 단독 테스트), `dof6_sub`/`status_sub`(관절각 모니터), `block_model.pt` |
| **DOFBOT 로봇 보드** | `robot/src` | `interface_pkg`, `control_pkg` | `control_server`(dof6_action **액션 서버** — Arm_Lib/I2C로 실제 팔 구동), `status_pub`(dof6_status 발행), `v4l2_camera_node`(USB 카메라 → `image_raw/compressed`) |

### 노드 간 통신 구조

```
                          [데스크톱 PC]                                [DOFBOT 로봇 보드]
[prompt(STT)] --srv: get_llm_answer--> [llm_server(Gemma3)]
                                              │ 주문 파싱 → df_order.csv
                                              ▼
[order(YOLO 인식)] <--topic: image_raw/compressed-------------------- [v4l2_camera_node]
        │
        │ action: dof6_action (goal: 목표 관절각)
        └──────────────────────────────────────────────────────────> [control_server]
                                              ▲                              │ Arm_Lib/I2C로 팔 구동
                                              └── topic: dof6_status ◄────────┘ [status_pub]
```

> 카메라 퍼블리셔(`image_raw/compressed`)와 `dof6_action` **액션 서버는 로봇 보드(`robot/src`)에서 실행**되고,
> 인식·주문·역기구학 등 클라이언트 측 노드는 **PC(`pc/src`)에서 실행**됩니다.

---

## 2. 사전 준비 (Prerequisites)

> 두 장비 모두 **ROS 2 Jazzy**와 **Python 3.12 가상환경**이 필요합니다.
> 아래 2-A는 **PC(`pc/src`)**, 2-B는 **로봇 보드(`robot/src`)** 에서 각각 진행하세요.

### 공통: ROS 2 Jazzy 소싱

```bash
# 두 장비 모두, 매 터미널에서:
source /opt/ros/jazzy/setup.bash
```

### 2-A. 데스크톱 PC 설치 (`pc/src`)

YOLO 인식 · LLM · 음성 STT · 역기구학을 담당하는, **무거운 의존성**이 모이는 쪽입니다.

```bash
# (1) 가상환경 — launch 파일이 참조하는 경로
python3.12 -m venv /home/deeptree/dev_ws/venv/dobot
source /home/deeptree/dev_ws/venv/dobot/bin/activate
pip install --upgrade pip

# (2) Python 의존 패키지
pip install \
  ultralytics opencv-python numpy pandas scikit-learn \
  ikpy langchain-ollama \
  SpeechRecognition pyaudio

# (3) 시스템 패키지 (apt)
sudo apt install ros-jazzy-cv-bridge ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs
sudo apt install portaudio19-dev   # SpeechRecognition 마이크 입력용
```

> PC에는 `smbus`/`Arm_Lib`(I2C 하드웨어 제어)가 **필요 없습니다.** (PC 측 코드의 `Arm_Lib` import는 주석 처리되어 있음)

#### Ollama + LLM 모델 (PC에서만)

LLM 주문 처리는 **Ollama**의 `gemma3:4b` 모델을 사용합니다. (`llm_server`가 `ollama serve`를 자동 기동)

```bash
curl -fsSL https://ollama.com/install.sh | sh   # Ollama 설치
ollama pull gemma3:4b                            # 모델 미리 받기
```

### 2-B. DOFBOT 로봇 보드 설치 (`robot/src`)

카메라 퍼블리시 · 관절(서보) I2C 구동 · 액션 서버를 담당합니다. **YOLO/LLM은 설치하지 않습니다.**

```bash
# (1) 가상환경 — launch 파일이 참조하는 경로
python3.12 -m venv /root/dev_ws/dofbot_venv
source /root/dev_ws/dofbot_venv/bin/activate
pip install --upgrade pip

# (2) Python 의존 패키지 — robot/src/requirements.txt 로 한 번에 설치
#     (Arm_Lib 로컬 소스(./0.py_install)·smbus·opencv·matplotlib·jupyter 포함)
cd robot/src
pip install -r requirements.txt
cd -

# (3) 카메라 노드 (USB 카메라 → image_raw/compressed)
sudo apt install ros-jazzy-v4l2-camera ros-jazzy-cv-bridge ros-jazzy-sensor-msgs
```

> `requirements.txt` 안의 `./0.py_install` 줄이 Arm_Lib(I2C 하드웨어 제어)를 로컬 소스에서 설치하므로,
> 반드시 `robot/src` 디렉터리에서 `pip install -r requirements.txt` 를 실행하세요.

---

## 3. 빌드 (colcon build)

**각 장비에서 자신의 `src`를 따로 빌드**합니다. `interface_pkg`(메시지/서비스/액션)를 다른 패키지가 의존하므로
**반드시 먼저 빌드**되어야 하며, colcon이 의존성에 따라 자동 정렬합니다.

```bash
# 데스크톱 PC: pc/src 가 들어 있는 워크스페이스 루트에서
cd /home/deeptree/dev_ws/Dofbot      # (pc/src 가 위치한 워크스페이스)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# DOFBOT 로봇 보드: robot/src 가 들어 있는 워크스페이스 루트에서
cd /root/dev_ws/Dofbot               # (robot/src 가 위치한 워크스페이스)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

> `--symlink-install`을 쓰면 파이썬 노드 수정 시 재빌드 없이 반영됩니다.
> `interface_pkg`만 먼저 명시적으로 빌드하려면: `colcon build --packages-select interface_pkg`

빌드가 끝나면 각 장비에서 오버레이를 소싱합니다 (새 터미널마다 필요):

```bash
source install/setup.bash
```

---

## 4. 실행 방법

> ⚠️ 소스 내 다음 **절대경로가 하드코딩**되어 있습니다. 본인 환경에 맞게 확인/수정하세요.
> - (PC) YOLO 가중치: `pc/src/yolo_model/block_model.pt`
> - (PC) 주문 CSV: `pc/src/dofbot_pkg/dofbot_pkg/df_order.csv`
> - (PC) URDF: `pc/src/control_pkg/control_pkg/dofbot.urdf`
> - (PC) launch 가상환경: `venv_path = /home/deeptree/dev_ws/venv/dobot`
> - (보드) launch 가상환경: `venv_path = /root/dev_ws/dofbot_venv`

각 장비의 터미널에서 먼저 환경을 소싱하세요:

```bash
# 데스크톱 PC
source /opt/ros/jazzy/setup.bash
source <PC 워크스페이스>/install/setup.bash
source /home/deeptree/dev_ws/venv/dobot/bin/activate

# DOFBOT 로봇 보드
source /opt/ros/jazzy/setup.bash
source <보드 워크스페이스>/install/setup.bash
source /root/dev_ws/dofbot_venv/bin/activate
```

> 실행 순서: **① 보드(카메라 + 액션 서버) → ② PC(LLM 서버 → 주문 인식 → 음성 클라이언트)** 순으로 띄우는 것을 권장합니다.

### (DOFBOT 로봇 보드) 카메라 + 액션 서버 — `robot/src`

USB 카메라 퍼블리셔, `dof6_action` 액션 서버, 관절각 발행을 한 번에 실행합니다.

```bash
ros2 launch control_pkg dofbot_launch.py
# 위 launch는 control_server + status_pub + v4l2_camera_node 를 함께 실행합니다.

# 개별 실행하고 싶다면:
ros2 run control_pkg control_server   # dof6_action 액션 서버 (팔 구동)
ros2 run control_pkg status_pub       # dof6_status 토픽 발행
```

### (데스크톱 PC) ① LLM 주문 서비스 서버 — `pc/src`

`get_llm_answer` 서비스를 제공하는 LLM 서버입니다. (실행 시 `ollama serve`를 자동 기동)

```bash
ros2 run llm_pkg llm_server
```

### (데스크톱 PC) ② 주문 인식 메인 노드 — `pc/src`

YOLO 인식 + 주문 처리 + `dof6_action` 액션 클라이언트(보드로 목표 관절각 전송) 메인 노드입니다.

```bash
ros2 run dofbot_pkg order
# 또는 launch (가상환경 자동 설정)
ros2 launch dofbot_pkg dofbot_launch.py
```

### (데스크톱 PC) ③ 음성 주문 클라이언트 — `pc/src`

마이크로 음성을 입력받아 STT → `get_llm_answer` 서비스로 주문을 전송합니다.
(①의 LLM 서버가 떠 있어야 합니다.)

```bash
ros2 run dofbot_pkg prompt
```

### (선택) 관절각 모니터링 — PC `pc/src`

```bash
ros2 run dofbot_pkg dof6_sub        # dof6_status 토픽 구독
```

### (선택) 역기구학 동작 테스트 — PC `pc/src` (`control_pkg`)

좌표를 직접 주어 역기구학 동작만 테스트할 때 사용합니다. (보드의 액션 서버가 떠 있어야 함)

```bash
ros2 launch control_pkg control_launch.py target:="[0.1, -0.15, 0.15]" end_close:=open
# 또는
ros2 run control_pkg control_client
```

---

## 5. 동작 흐름 요약

1. (PC) `prompt` 노드가 마이크 음성을 인식(STT) → `get_llm_answer` 서비스로 전달
2. (PC) LLM(Gemma3)이 "메뉴/수량/포장(또는 테이블 번호)"를 파싱 → `df_order.csv`에 기록 및 재고 차감
3. (PC) `order` 노드가 보드에서 발행한 카메라 영상(`image_raw/compressed`)을 YOLO로 인식, 중앙점 계산
4. (PC) 인식 좌표를 역기구학(ikpy + `dofbot.urdf`)으로 풀어 `dof6_action` 액션으로 전송
5. (보드) `control_server`가 goal 관절각을 받아 Arm_Lib/I2C로 DOFBOT을 실제 구동 (`dof6_status`로 피드백)

---

## 6. 트러블슈팅

| 증상 | 확인 사항 |
|------|-----------|
| `LLM server를 시작해주세요..` 가 반복 출력 | (PC) `ros2 run llm_pkg llm_server`가 떠 있는지, `ollama pull gemma3:4b` 완료 여부 확인 |
| 액션이 응답 없음 / `order`가 server 대기 | (보드) `control_server`가 떠 있는지, PC↔보드가 **같은 `ROS_DOMAIN_ID`/네트워크**인지 확인 |
| 카메라 영상이 안 옴 (`image_raw/compressed` 없음) | (보드) `v4l2_camera_node` 실행 여부, `/dev/video0` 장치 및 `ros-jazzy-v4l2-camera` 설치 확인 |
| `interface_pkg` 메시지를 못 찾음 | 해당 장비에서 `interface_pkg` 빌드 후 `source install/setup.bash` 재실행 |
| 가중치/URDF/CSV 파일 경로 오류 | 4장의 하드코딩 절대경로를 본인 환경에 맞게 수정 (PC 측 파일) |
| 마이크 인식 실패 | (PC) `portaudio19-dev`, `pyaudio` 설치 및 기본 입력 장치 설정 확인 |
| `smbus`/`Arm_Lib` import 오류 | **로봇 보드(`robot/src`)에서만 필요.** PC 측 인식·LLM 노드에는 불필요 |
