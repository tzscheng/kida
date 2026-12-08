# KIDA

KIDA는 14-DOF dual-arm manipulator(torso `root`를 공유하는 7-DOF arm 두 개)와 양손 gripper를 시뮬레이션 또는 실제 하드웨어에서 구동하는 프로젝트입니다. `kida-run`/`single-run` 실행기가 ZeroMQ command를 받고, proprioception과 camera frame을 publish합니다.

이 문서는 사용법(앞부분)과 코드를 수정할 때 알아야 할 내부 구조(뒤쪽 [개발 노트](#개발-노트))를 함께 담습니다. 사람과 coding agent(Codex, Claude Code) 모두 이 파일을 기준 문서로 사용합니다.

실물 KIDA 로봇을 구동시키는 시스템은 제어, CAN bridge, RealSense camera, Vive/Manus teleop, logger, SteamVR 부하를 분리하기 위해 최소 물리코어 12개 이상의 CPU를 권장합니다.

## 구성 요소

- `kida.py` — dual-arm 전체(14 joints, `n_u=14`, `n_y=42`)용 `Controller` class.
- `single.py` — 한쪽 arm(`n_u=7`, `n_y=21`)용 `Controller` class. 좌/우 한쪽만 구동할 때 사용합니다.
- `kida-run` / `single-run` — 실행기(uv shebang). 범용 `fg/start`를 대체하며, arm controller **와** hand controller 한두 개(`h9` 또는 `dg5`)를 묶고 `u`/`y` vector를 직접 이어 붙입니다.
- `hconf.py` — gripper별 TCP mount offset과 등가 payload 설정.
- `eio/eio-kida.c` / `eio/eio-single.c` → `eio/eio-kida.so` / `eio/eio-single.so` — 실제 arm을 CAN으로(arm별 pthread, core 1·2), DG-5 hand를 UDP로(`127.0.0.1:6660` left, `:6661` right) 구동하는 C shared library. `htype=1`은 `eio/eio-dg5f`를, `htype=2`는 `eio/eio-dg5s`를 fork하고, `htype=0`은 Python loop 안에서 처리하는 H9 계열 hand입니다.
- `yaml/kida.yaml`, `yaml/kida-left.yaml`, `yaml/kida-right.yaml` — dual-arm 및 arm별 robot model. Gripper YAML은 `dg5f-*.yaml`(DG-5F-M), `dg5s-*.yaml`(더 작은 DG-5F-S), `h9-*.yaml`입니다. `dg5s-*` 쌍은 fingertip `tactiles:` 5개(각 18 taxel)도 선언하며, 실행기가 `env.tactiles`를 통해 일반적인 방식으로 publish하므로 gripper 전용 코드는 필요 없습니다.
- `usrsample.py` — ZeroMQ client 예제. `utils/rcvpp.py`는 최소 proprio subscriber입니다.

### pytact 의존성

kida는 독립 repo이지만 단독 framework는 아닙니다. kinematics/dynamics, simulation, rendering은 `tact` toolkit(별도 repo `pytact`, `github.com/tzscheng/pytact`, 참고용으로 `../pytact`에 checkout)에 의존하며, 이를 **버전이 고정된 PyPI release**(`pyproject.toml`의 `pytact>=0.1.0a9`, <https://pypi.org/project/pytact/>)로 받습니다.

로컬 `../pytact` clone을 가리키는 `[tool.uv.sources]` override는 **의도적으로 두지 않습니다.** 그쪽 수정이 kida로 새어 들어오지 않게 하기 위함이며, 반영하려면 pytact를 새로 release하고 version pin을 올린 뒤 `uv sync`합니다. Framework 세부 사항은 `../pytact` 소스를 참고합니다.

H9 gripper YAML(`yaml/h9-*.yaml`)은 fg 원본(`../fg/h9/yml/`)의 스냅샷 복사본이라 fg 변경을 자동으로 따라가지 않습니다. 원본이 바뀌면 다시 복사합니다. `h9.py`는 `hands/h9/h9.py`를 가리키는 symlink입니다.

## 설치 및 빌드

clone한 repo 루트에서 실행합니다.

```bash
uv sync          # .venv 생성 (numpy, zmq, opencv, pytact(PyPI) 등)
cd eio && ./build.sh   # eio/ hardware bridge (rs2/·vive/는 각 폴더에서 별도 빌드)
```

**eio**·**rs2**·**vive**는 각 폴더의 별도 `build.sh`로 **따로** 빌드합니다:

- **eio** — `eio/eio-kida.c`/`eio/eio-single.c` → `eio/eio-*.so` (실제 하드웨어 CAN/UDP bridge, 로컬 `myactcan.h` 사용). `eio-dg5f`와 `eio-dg5s`는 DGSDK가 설치된 머신에서만 재빌드됩니다. → `cd eio && ./build.sh`
- **rs2** — RealSense multicam 도구 (`rs2/msender`, `rs2/mreceiver`, `rs2/videorec`). → `cd rs2 && ./build.sh`
- **vive** — Vive tracker + Manus teleop (`vive/vmaster`; 로컬 `retarget.h`, ManusSDK(`../../ManusSDK/3.1.1`)·SteamVR 필요). → `cd vive && ./build.sh`

## 실행

시뮬레이터 실행:

```bash
./kida-run
```

다른 터미널에서 예제 client 실행:

```bash
uv run python usrsample.py
```

명령을 직접 보낼 때 (`utils/zmqmsg`는 kida 로컬 복사본):

```bash
./utils/zmqmsg init, home, home
./utils/zmqmsg rest
./utils/zmqmsg quit
```

## 실행 옵션

Dual-arm:

```bash
./kida-run                 # DG-5F-S hand 시뮬레이터 (기본값: -g 2)
./kida-run -g 0            # H9 hand 시뮬레이터
./kida-run -g 1 -l         # DG-5F-M hand headless 시뮬레이터
./kida-run -g 2 -x         # 실제 KIDA + DG-5F-S hand
./kida-run -g 2 -x -b      # 실제 KIDA, actuator built-in position controller 사용
./kida-run -g 2 -v         # TCP pose verbose 출력
```

Single-arm:

```bash
./single-run -t 0          # left arm + DG-5F-S hand 시뮬레이터 (기본값: -g 2)
./single-run -t 1 -g 1     # right arm + DG-5F-M hand 시뮬레이터
./single-run -t 0 -g 0 -x  # left arm + H9 hand 실제 하드웨어
./single-run -t 1 -g 2 -x  # right arm + DG-5F-S hand 실제 하드웨어
```

공통 옵션:

| 옵션 | 의미 |
|---|---|
| `-g 0` | H9 hand (`yaml/h9-*`) |
| `-g 1` | DG-5F-M hand (`yaml/dg5f-*`) |
| `-g 2` | DG-5F-S hand (`yaml/dg5s-*`, 기본값) |
| `-x` | 실제 하드웨어 backend 사용 (`eio/eio-*.so` 로드) |
| `-b` | 실제 하드웨어에서 torque 제어 대신 actuator built-in PD/position mode 사용 |
| `-l` | 시뮬레이터 rendering window 없이 실행 |
| `-v` | controller debug/pose 출력 (매 step TCP pose) |
| `-d <file>` | `<step_count> <command>` 형식 dispatch file 실행 |
| `-m` | `kida-run` 전용. MuJoCo backend (현재 주석 처리됨) |
| `-t 0` | `single-run`에서 left arm 선택 (`-t`는 필수) |
| `-t 1` | `single-run`에서 right arm 선택 |

## 실제 하드웨어 준비

CAN interface를 먼저 올립니다 (helper는 kida 로컬 `can-up`). 장치명은 환경에 맞게 선택합니다.

```bash
./can-up 0
./can-up 1
```

DG-5 hand를 사용할 때 실제 hardware runner는 `-g 1`에서 `eio/eio-dg5f`, `-g 2`에서 `eio/eio-dg5s`를 실행합니다. RealSense camera stream은 별도 프로세스로 실행합니다.

```bash
rs2/msender
```

Vive tracker나 Manus glove를 함께 쓸 때는 `vive/steamvr-run`, `vive/vmaster`, `vive/logger`, `vive/player`, `vive/calib/`을 사용합니다. 필요한 경우 해당 센서 프로세스를 별도 터미널에서 실행합니다.

종료 후 CAN interface를 내릴 때는 kida 로컬 `can-down` helper를 사용합니다.

```bash
./can-down 0
./can-down 1
```

## ZeroMQ 통신

실행기는 `fg/start`의 logging/dispatch를 쓰지 않고 ZeroMQ socket을 직접 bind합니다. `kida-run`과 `single-run`은 같은 endpoint를 사용합니다. 같은 PC에서는 IPC, 다른 PC에서는 TCP로 접속합니다.

| 채널 | 로컬 endpoint | TCP endpoint | 방향 | 내용 |
|---|---|---|---|---|
| command | `ipc:///dev/shm/default` | `tcp://<robot-ip>:5555` | client -> runner | `init`, `joint`, `task`, `rest`, `quit` 등 |
| proprio | `ipc:///dev/shm/proprio` | `tcp://<robot-ip>:5556` | runner -> client | float32 proprioception |
| headcam | `ipc:///dev/shm/headcam` | `tcp://<robot-ip>:5557` | runner/camera -> client | JPEG image |
| leftcam | `ipc:///dev/shm/leftcam` | `tcp://<robot-ip>:5558` | runner/camera -> client | JPEG image |
| rightcam | `ipc:///dev/shm/rightcam` | `tcp://<robot-ip>:5559` | runner/camera -> client | JPEG image |

Socket 종류와 동작:

- **command** — PULL. 최상위 단어 `quit`/`reset`은 실행기가 직접 처리합니다. 그 외 메시지는 `,`로 최대 세 조각(`kida-run`: arm, hand1, hand2 / `single-run`: arm, hand)으로 나누어 각 agent의 `msgproc`에 전달합니다.
- **proprio** — PUB CONFLATE. `y.astype(float32).tobytes()`를 보냅니다. 실제 하드웨어에서는 2 tick마다(약 120 Hz), 시뮬레이터에서는 33 tick마다(약 30 Hz) publish합니다.
- **sensor** — PUB CONFLATE `ipc:///dev/shm/<sensor_name>`. YAML에 선언된 camera와 tactile에 대해 `env.camera_frames()`/`env.tactile_frames()`가 반환한 frame을 보내며, YAML에 `port`가 있으면 TCP로도 bind합니다. 시뮬레이터 전용이고, 실제 하드웨어에서는 camera frame이 별도 프로세스 `rs2/msender`에서 나옵니다.

`usrsample.py`는 전체 client 패턴(PUSH command + SUB proprio + SUB headcam, JPEG stream은 `cv2.imshow`)을 보여줍니다. `SERVER = None`이면 로컬 IPC를 사용하고, 원격 PC에서 접속할 때는 `SERVER = '<robot-ip>'`로 바꿉니다.

`single-run` 실행 시 wrist camera는 `ipc:///dev/shm/wristcam`으로 publish되고, YAML port 설정상 TCP `5558`을 사용합니다.

## Command 형식

Dual-arm command는 comma로 arm, left hand, right hand 명령을 나눕니다.

```text
init, home, home
joint <arm 14 values>, <left hand values>, <right hand values>
task <left tcp 6 values> <right tcp 6 values>, home, home
rest
quit
```

Single-arm command는 arm, hand 두 부분입니다.

```text
init, home
joint <arm 7 values>, <hand values>
task <tcp 6 values>, home
rest
quit
```

Hand joint value 개수는 DG-5F-M/S가 20개, H9가 9개입니다.

Arm command:

| command | 의미 |
|---|---|
| `init` | 초기 자세로 들어 올린 뒤 home pose로 이동 (`init1 → init2 → home` 단계별 ramp) |
| `home` / `home-task` | 미리 계산된 home pose로 이동 (joint 또는 task 방식) |
| `joint <q...>` | joint-space target (joint별 limit으로 clip) |
| `task <x...>` | task-space TCP target (TCP당 `6d`, workspace box로 clip) |
| `joint-loop` / `task-loop` | waypoint 4개를 계속 순환 (한 바퀴에 8·`rate` tick) |
| `rest` | 팔을 내려 정지 자세로 이동 (`init`의 역순) |
| `gcomp` | 순수 gravity compensation (torque mode 전용) |
| `free` | 자유 상태. torque mode(`not self.has_pd`)일 때만 받음 |
| `scan` | `kida.Controller`의 placeholder. headcam frame을 하나 받아 버림 |
| `reset` | runner counter reset (실행기가 처리) |
| `quit` | runner 종료 (실행기가 처리) |

## Proprioception layout

Proprioception 길이는 arm과 선택한 hand type에 따라 달라집니다.

| 실행기 | gripper | 총 float32 개수 |
|---|---|---:|
| `kida-run` | DG-5F-M/S (`-g 1`/`-g 2`) | 162 |
| `kida-run` | H9 (`-g 0`) | 78 |
| `single-run` | DG-5F-M/S (`-g 1`/`-g 2`) | 81 |
| `single-run` | H9 (`-g 0`) | 39 |

Dual-arm `kida-run -g 1` 또는 `-g 2`의 proprioception layout은 다음과 같습니다.

| 구간 | 개수 | 내용 |
|---|---:|---|
| arm position | 14 | dual-arm joint position |
| arm velocity | 14 | dual-arm joint velocity |
| arm current | 14 | dual-arm joint current |
| left hand position | 20 | left hand joint position |
| left hand velocity | 20 | left hand joint velocity |
| left hand current | 20 | left hand joint current |
| right hand position | 20 | right hand joint position |
| right hand velocity | 20 | right hand joint velocity |
| right hand current | 20 | right hand joint current |

## 디렉터리 구조

| 경로 | 설명 |
|---|---|
| `kida-run`, `kida.py` | Dual-arm 실행기와 controller |
| `single-run`, `single.py` | 좌/우 한쪽 arm + hand 실행기와 controller |
| `hconf.py` | Gripper별 TCP mount offset과 등가 payload |
| `dg5.py` | DG-5F-M/S 공용 20-joint hand controller |
| `h9.py` | H9 hand agent (`hands/h9/h9.py` symlink) |
| `usrsample.py` | ZeroMQ client 예제. command 송신, proprioception/camera 수신 |
| `can-up`, `can-down` | CAN interface bitrate 설정/up 및 down helper |
| `utils/` | 임시/실험용 도구. 내용이 자유롭게 바뀌므로 의존하지 않습니다 |
| `utils/zmqmsg`, `utils/udpmsg` | command 송신 helper |
| `utils/rcvpp.py` | proprioception subscriber |
| `utils/tacplot.py`, `utils/tacview.py` | DG-5 tactile viewer |
| `yaml/kida.yaml` | Dual-arm robot model |
| `yaml/kida-left.yaml`, `yaml/kida-right.yaml` | 좌/우 single-arm model |
| `yaml/h9-left.yaml`, `yaml/h9-right.yaml` | H9 hand model (`../fg/h9/yml/` 복사본) |
| `yaml/dg5f-left.yaml`, `yaml/dg5f-right.yaml` | DG-5F-M hand model |
| `yaml/dg5s-left.yaml`, `yaml/dg5s-right.yaml` | DG-5F-S hand model |
| `yaml/desk1.yaml` | 시뮬레이션 desk scene |
| `eio/eio-kida.c`, `eio/eio-single.c`, `eio/eio-dg5f.c`, `eio/eio-dg5s.c` | hardware bridge 소스 |
| `eio/myactcan.h` | MyActuator CAN helper header |
| `eio/build.sh` | eio 빌드 스크립트 |
| `eio/eio-kida.so`, `eio/eio-single.so` | 실제 dual/single-arm backend shared library |
| `eio/eio-dg5f`, `eio/eio-dg5s` | DG-5F-M/S hand hardware bridge (tracked binary) |
| `hands/h9/` | 독립 H9 hand bench 프로젝트 (`run-h9` launcher, controller, YAML model, hardware bridge) |
| `rs2/` | RealSense multicam 송수신/녹화 도구 (`msender`, `mreceiver`, `videorec`). fg `dev/rs2`에서 옮겨 왔고 자체 `AGENTS.md`가 있습니다 |
| `vive/` | Vive tracker + Manus teleop 도구 (`vmaster`, `logger`, `player`, `steamvr-run`, `calib/`). fg `dev/vive`에서 옮겨 왔고 자체 `AGENTS.md`가 있습니다 |
| `vive2/` | 자체 `README.md` 참고 |
| `pyproject.toml`, `uv.lock` | uv 환경 (`pytact` PyPI 패키지 포함) |

## CPU affinity

Kida 관련 실행기는 제어 주기 흔들림을 줄이기 위해 일부 프로세스/스레드를 특정 CPU에 고정합니다.

| 대상 | CPU affinity | 위치 |
|---|---|---|
| `kida-run` Python 프로세스 | Linux CPU 0 | `os.sched_setaffinity(0, {0})` |
| `single-run` Python 프로세스 | Linux CPU 0 | `os.sched_setaffinity(0, {0})` |
| `eio/eio-kida.so` 왼팔 CAN pthread | Linux CPU 1 | `pthread_setaffinity_np`, `tid + 1` |
| `eio/eio-kida.so` 오른팔 CAN pthread | Linux CPU 2 | `pthread_setaffinity_np`, `tid + 1` |
| `eio/eio-single.so` | 별도 고정 없음 | runner 프로세스의 affinity를 따름 |
| `eio/eio-dg5f`, `eio/eio-dg5s` real-mode helper | 별도 고정 없음 | fork한 runner 프로세스의 affinity를 상속 |
| `rs2/msender` main/worker threads | 기본 Linux CPU 3-5 | `-a cpu-list`로 override 가능 |
| `vive/logger` main/writer threads | 기본 Linux CPU 6-8 | `-a cpu-list`로 override 가능 |
| `vive/steamvr-run`으로 시작/관리되는 Steam/SteamVR 계열 | 기본 Linux CPU 9-11 | `STEAMVR_CPUSET`으로 override 가능 |

현재 개발 머신은 24 logical CPU 구성이고 SMT sibling은 `0/12`, `1/13`, `2/14`, ... 형태입니다. 기본 배치는 runner와 arm CAN thread를 CPU `0-2`, camera sender를 `3-5`, logger를 `6-8`, SteamVR 계열을 `9-11`에 둡니다. 이 배치는 12개 물리코어 기준으로 제어/카메라/로깅/VR 부하를 물리코어 단위로 분리하는 것을 전제로 합니다.

`rs2/msender`와 `vive/logger`는 comma와 range를 섞은 CPU list를 받습니다. 예를 들어 `3-5,15-17`은 CPU `3,4,5,15,16,17`을 의미합니다. `vive/steamvr-run`은 환경변수로 범위를 바꿉니다.

```bash
rs2/msender headcam leftcam rightcam              # default: -a 3-5
rs2/msender headcam leftcam rightcam -a 3-5,15-17

vive/logger -t2 -g2                              # default: -a 6-8
vive/logger -t2 -g2 -a6-8,18-20

cd vive
STEAMVR_CPUSET=9-11 ./steamvr-run
```

## 개발 노트

코드를 수정할 때 알아야 할 내부 구조와 주의점입니다.

### Gripper 선택과 hand mount

`-g`는 YAML prefix와 TCP mount offset `(hx, hy)`를 **함께** 결정합니다. 각 hand YAML의 palm origin이 다르므로 둘은 독립적이지 않습니다. Offset은 `hconf.py`의 `get_hand_mount()`에서 가져오며 두 실행기가 같은 값을 씁니다.

- `hx`는 wrist→palm 간격, `hy`는 lateral 보정입니다. 오른쪽에서는 +90 mount yaw가 tcp-y를 뒤집으므로 `hy`의 부호를 반대로 줍니다.
- `dg5f`의 `hy=0.0071`은 root-origin shift(양손의 중앙 finger base 3개가 root-x=-0.0071에 위치)를 상쇄하며, render와 하드웨어에서 검증된 값입니다.
- `dg5s`의 `(0.06, 0.015)`는 **유도한 값이 아니라 render를 보고 눈으로 맞춘 값**입니다. Finger base가 root-x=+0.00245에 있어 같은 상쇄가 적용되지 않으므로, S palm geometry가 바뀌면 다시 확인합니다.
- Arm controller는 articulated hand model을 load하지 않고 TCP의 등가 rigid payload 하나(`hconf.py`의 `get_hand_payload()`)를 씁니다. 하드웨어 검증 전에는 식별된 mass property로 교체해야 합니다.

모델별 `dg5f.py`/`dg5s.py` module은 의도적으로 두지 않습니다. 두 hand는 20-joint layout이 같고 `dg5.py`는 모델별 geometry를 갖지 않으므로(model은 `tact.Model(ymlname)`에서 오고, home pose는 `-left`/`-right` suffix로 결정) 두 실행기 모두 `-g 1`과 `-g 2`에서 `dg5`를 import합니다. 실제 하드웨어에서는 `eio-dg5f`와 `eio-dg5s` 중 무엇을 fork할지 구분해야 하므로 eio hand type은 별개로 유지합니다.

### Controller state machine (`kida.py` / `single.py`)

두 `Controller` class는 `msgproc(w) → shift(state)` + `update(y) → (tau, q_ref, qd_ref, kp, kd)` 구조를 공유합니다. 받는 command는 [Command 형식](#command-형식)의 표와 같습니다.

`update()`는 state마다 두 제어 경로 중 하나를 탑니다. 기준은 controller `__init__`에서 한 번 정해지는 `self.has_pd = env.has_pd`입니다.

- **internal PD** (eio의 cmode==1, 또는 native PD가 있는 sim): `q_ref`로 position reference를 내보냅니다. Task-space에서는 IK 결과를 내보냅니다.
- **external PID** (cmode==0 / torque-mode 하드웨어): joint target에는 `pid.update(...) + m.gravity(q)`, task target에는 `jtc.update(...) + m.gravity(q) + sk*(rq - q)`를 씁니다. `sk*(rq - q)` 항은 elbow를 편향시키는 부드러운 postural spring입니다.

`-b` 플래그가 유일한 기준입니다. argv를 한 번 parse하면서 eio의 `cmode=1`(firmware가 onboard PD 실행)과 `cenv.has_pd=True`(controller가 q_ref 출력)를 함께 설정합니다. `-b`가 없으면 둘 다 0/False로 남습니다. 연결 방식은 `kida-run`/`single-run`을 참고합니다.

### 제어 주기와 frameskip

`rate`는 trajectory duration 계산에 쓰는 controller tick rate(Hz)입니다. 두 실행기는 mode와 무관하게 모든 arm/hand controller(`kida`/`single`, `h9`/`dg5`)에 `rate=240`을 넘기며, 이는 실제 하드웨어 eio pacing과 정확히 일치합니다.

Frameskip은 *hardcode*되어 있습니다: `-x`(real)이면 `1`, 아니면 `4`. 따라서 sim은 physics를 1 kHz(`env.dt=0.001`)로 돌리되 controller는 4 step마다(약 250 Hz) 호출하고, 그 사이에는 마지막 `(tau, q_ref, qd_ref)`를 유지합니다(ZOH. 실제 하드웨어 eio가 Python update 사이에 마지막 command를 유지하는 것과 같은 형태).

Controller는 240 Hz라고 생각하지만 실제로는 250 Hz로 돌기 때문에 sim trajectory가 명목보다 4% 빨리 끝납니다. 이 wall-clock 오차는 감수하며, mode별로 `rate`를 분기할 만한 가치는 없다고 판단했습니다.

### kida 고유 규칙

- `tact.Model.ik(...)`는 생성 시점에 `home`, `q_d1..q_d4`에 대해 호출됩니다. 이는 gripper YAML이 import 가능한지에 달려 있습니다(실행기가 `-g`에 따라 `h9` 또는 `dg5`를 import).
- Dual-arm IK의 frame은 항상 `{'tcp1':'6d', 'tcp2':'6d'}`이고 single-arm은 `{'tcp':'6d'}`입니다. 섞지 않습니다.
- `single.py`는 `y_sign = +1`(left) / `-1`(right)로 task-space target을 mirror합니다. 이를 결정하는 것은 yml 파일명 suffix(`-left` / `-right`)이므로 yml 파일명을 그에 맞게 짓습니다.
- `eio/eio-kida.c`에는 `kt = {1.4, 1.4, 1.3, 1.3, 1.3, 1.9, 1.9}`(joint 1–5는 current I-gain이 0이라 낮춘 값)와 arm별 joint-direction sign vector가 hardcode되어 있습니다. Motor나 YAML joint axis를 바꾸면 `kt`와 `dir`을 모두 갱신해야 합니다.
- C `step()`은 약 240 Hz를 맞추기 위해 `usleep(3000)`으로 busy-wait합니다. 별도 clock은 없으며 제어 주기는 이 sleep으로 정해집니다.
- DG-5F-S와 M의 차이 중 eio에서 처리하지 않는 것: joint limit이 모델마다 다르고, 무게가 S 880 g / M 1570 g(arm gravity comp payload), 정격 joint torque가 0.11 Nm / 0.4 Nm입니다. M의 grasp force를 S에 그대로 옮기지 않습니다.

### `step` 심볼 충돌

**`step` 심볼은 libc의 System V regex API**(`<regexp.h>`의 `char *step(const char *, const char *)`)**와 충돌합니다.** Python의 ctypes `cdll.step`은 dlsym으로 우리 `step()`을 찾지만, .so *내부*의 `reset() -> step()` 호출은 PLT를 거쳐 libc의 `step()`으로 resolve되었고, 그것이 `regexec(NULL, ...)`을 불러 `strlen(NULL)`에서 segfault가 났습니다.

`eio/build.sh`의 `-Wl,-Bsymbolic-functions`로 우회했습니다. 이 플래그는 .so 내부 함수 호출을 .so 자신의 정의에 bind합니다. 새 C backend를 추가하거나 이 linker 플래그를 빼면 버그가 다시 나타납니다.

장기적인 해결책은 `step`/`reset`/`init`/`finish`를 namespace가 붙은 심볼(`eio_step` 등)로 바꾸고 `tact.CEnv`를 그에 맞추는 것입니다. `step`을 export하는 다른 backend(`../pytact/extras/mjenv.so`, `chenv.so`)에도 같은 위험이 있습니다.
