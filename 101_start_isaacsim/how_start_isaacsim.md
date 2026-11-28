# Isaac Sim 5.1 실행 방법

Ubuntu 24.04에서 Conda 환경 `isaac_env`와 ROS 2 Jazzy가 설치되어 있고, `~/.bashrc`에 `isaac_env`와 `ros_env` 함수가 설정되어 있다고 가정합니다.

## 1. Isaac Sim 실행

새 터미널을 열고 아래 순서로 실행합니다.

```bash
cd ~/isaacsim_study
isaac_env
isaacsim
```

`isaac_env`는 Conda 환경을 활성화하고 Isaac Sim에 포함된 Jazzy 라이브러리 경로를 설정합니다. 이 터미널에서는 `ros_env`나 `source /opt/ros/jazzy/setup.bash`를 실행하지 않습니다.

첫 실행에서 RTX 셰이더 컴파일 때문에 화면이 잠시 응답하지 않을 수 있습니다. 응답 없음 팝업이 뜨면 **기다리기**를 선택합니다. ROS 2 브리지 초기화는 터미널 로그의 `rclpy loaded` 메시지로 확인할 수 있습니다.

## 2. ROS 2 터미널 열기

ROS 2 연동 실습을 할 때는 Isaac Sim을 실행한 상태에서 별도의 새 터미널을 열고 다음을 실행합니다.

```bash
ros_env
ros2 topic list
```

`ros_env`는 시스템의 `/opt/ros/jazzy/setup.bash`를 로드합니다. `ROS_DOMAIN_ID`를 사용자 지정했다면 Isaac Sim을 시작하기 전에 두 터미널에서 같은 값을 설정합니다. 설정하지 않으면 기본값은 `0`입니다.

## 3. 토픽 수신 확인

Isaac Sim에서 ROS 2 Clock 퍼블리셔가 포함된 예제를 열고 **Play**를 누릅니다. ROS 2 터미널에서 아래 명령을 실행하면 `/clock` 메시지 한 건을 확인할 수 있습니다.

```bash
ros2 topic list
ros2 topic echo /clock --once
```

다른 예제를 사용한다면 `/clock`을 해당 예제가 발행하는 토픽 이름으로 바꿉니다.

## 선택 사항 · DLSS Performance 모드

GUI 실습에서 DLSS Performance 모드를 사용하려면 1단계의 `isaacsim` 명령을 아래 명령으로 바꿉니다. Full GUI가 실행되며 시스템 RAM 사용량은 일반 실행과 비슷할 수 있습니다.

```bash
isaacsim --/rtx/post/dlss/execMode=0
```

## Python으로 실행

새 터미널에서 아래 명령을 실행하면 Python 스크립트가 Conda 환경에 설치된 `isaacsim` 실행기를 호출해 Full GUI를 엽니다.

```bash
cd ~/isaacsim_study
isaac_env
python start_isaacsim.py
```

화면 없이 시작하고 앱을 10회 업데이트한 뒤 종료하려면 아래 명령을 사용합니다.

```bash
python start_isaacsim.py --headless --frames 10
```

`--headless` 모드는 Python `SimulationApp`으로 시작하고 ROS 2 브리지를 활성화합니다. `--frames`를 생략하면 뷰포트 업데이트를 끈 상태로 계속 실행합니다. 터미널에서 Ctrl+C를 눌러 종료합니다. 토픽을 발행하려면 ROS 2 퍼블리셔가 포함된 장면이나 코드를 추가합니다.

## SO-101 로봇 불러오기

```bash
cd ~/isaacsim_study
isaac_env
isaacsim --exec "$PWD/load_so101.py"
```

Isaac Sim이 새 장면을 열고 고정 베이스의 SO-101 팔로워 로봇을 `/so101_new_calib`에 불러옵니다. URDF와 메시 13개는 `assets/so101`에 있습니다. [TheRobotStudio 원본](https://github.com/TheRobotStudio/SO-ARM100/tree/a758567c3978dfeefe282ede0500085a48fe8f78/Simulation/SO101)

## SO-101 자동 움직임

```bash
cd ~/isaacsim_study
isaac_env
python move_so101.py
```

별도 입력 없이 `shoulder_pan`과 `wrist_roll`이 시작 자세에서 각각 20°, 25° 움직인 뒤 돌아옵니다. 약 6초의 시뮬레이션 시간마다 이 동작을 반복합니다. `np.linspace`로 미리 계산한 관절 목표 각도를 물리 스텝마다 하나씩 적용합니다.
