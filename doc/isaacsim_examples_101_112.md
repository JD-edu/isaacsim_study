# Isaac Sim 입문 예제 101~112

101에서 Isaac Sim을 시작하고, 102~106에서 SO-101로 관절 제어와 블록 집기를 실습합니다. 107~112에서는 JDCobot200을 불러와 그리퍼와 TCP를 확인한 뒤 같은 제어 흐름을 적용합니다.

TCP(Tool Center Point)는 로봇 끝에서 위치와 방향을 제어할 기준점입니다. 순기구학(FK)은 관절각으로 TCP를 계산하고, 역기구학(IK)은 목표 TCP를 만족하는 관절각을 찾습니다.

실행 명령은 저장소 루트 기준입니다. 먼저 Isaac Sim 5.1이 설치된 `isaac_env` 환경을 활성화합니다. 101의 ROS 2 브리지 환경 설정은 [Isaac Sim 실행 방법](../101_start_isaacsim/how_start_isaacsim.md)을 참고합니다.

## 101 · Isaac Sim 시작

[start_isaacsim.py](../101_start_isaacsim/start_isaacsim.py)는 Python에서 Isaac Sim을 시작합니다. 기본 실행은 Full GUI를 열고, `--headless`는 화면 없이 `SimulationApp`을 시작해 내장 ROS 2 브리지를 활성화합니다. `--frames 10`을 함께 주면 앱을 10회 업데이트하고 종료합니다.

```bash
python 101_start_isaacsim/start_isaacsim.py
python 101_start_isaacsim/start_isaacsim.py --headless --frames 10
```

## 102 · SO-101 불러오기와 자동 움직임

- [load_so101.py](../102_load_move_so101/load_so101.py)는 바닥과 조명을 만들고 URDF의 SO-101을 고정 베이스로 불러옵니다.
- [move_so101.py](../102_load_move_so101/move_so101.py)는 같은 장면에서 어깨 회전(`shoulder_pan`)과 손목 회전(`wrist_roll`)에 각각 20°, 25°를 더했다가 시작 자세로 돌아옵니다. 미리 만든 목표 각도를 물리 스텝마다 적용하며 약 6초마다 왕복합니다.

```bash
python 102_load_move_so101/load_so101.py
python 102_load_move_so101/move_so101.py
```

현재 두 스크립트는 `load_so101.py`를 통해 `102_load_move_so101/assets/so101/so101_new_calib.urdf`를 찾습니다. 저장소의 URDF는 [assets/so101](../assets/so101) 아래에 있으므로 이 상태에서 실행하면 파일을 찾지 못합니다.

## 103 · SO-101 관절 슬라이더

[run_so101.py](../103_basic_control_robot/run_so101.py)는 관절 이름과 가동 범위에 맞춰 슬라이더를 만듭니다. 화면에서 입력한 각도(°)를 라디안으로 변환해 관절 목표에 적용합니다. 여기서 만든 `JointSliderUI`는 104의 FK 비교 예제에서도 사용합니다.

```bash
python 103_basic_control_robot/run_so101.py
```

## 104 · SO-101 TCP 읽기와 순기구학

- [run_fk_study.py](../104_forward_kinematics/run_fk_study.py)는 관절 슬라이더를 움직이고 USD에서 TCP의 **월드 XYZ**를 읽어 표시합니다.
- [run_fk.py](../104_forward_kinematics/run_fk.py)는 Lula가 계산한 TCP 위치와 USD에서 읽은 위치를 비교해 오차를 mm로 표시합니다. 헤드리스 실행은 고정 목표 자세에서 오차가 2mm를 넘으면 오류를 냅니다.
- [so101_kinematics.py](../104_forward_kinematics/so101_kinematics.py)는 SO-101 장면, Lula 솔버, TCP 읽기와 관절 이동 함수 등을 제공합니다. 105와 106에서도 이 파일을 사용합니다.

```bash
python 104_forward_kinematics/run_fk_study.py
python 104_forward_kinematics/run_fk.py
```

## 105 · SO-101 역기구학

[run_ik.py](../105_inverse_kinematics/run_ik.py)는 미리 정한 세 개의 월드 XYZ 좌표에 대해 Lula IK로 관절 목표를 구합니다. 주황색 구가 현재 목표를 표시합니다. 로봇이 이동하면 실제 TCP와 목표의 거리를 측정하고, 도달 범위 밖의 목표가 거부되는지도 확인합니다.

```bash
python 105_inverse_kinematics/run_ik.py
```

## 106 · SO-101 블록 집기

[run_pick.py](../106_block_pick/run_pick.py)는 테이블과 마찰이 있는 동적 블록을 만듭니다. 아래를 향하는 자세로 블록 위에 접근하고, 내려가서 그리퍼를 닫은 뒤 들어 올립니다. 대기 후 실제 블록 높이가 시작보다 30mm 이상 높으면 성공입니다.

```bash
python 106_block_pick/run_pick.py
```

## 107 · JDCobot200 불러오기

[load_jdcobot200.py](../107_jdcobot200_load/load_jdcobot200.py)는 JDCobot200의 URDF와 메시를 읽어 고정 베이스로 배치합니다. 어깨의 `ac1` 부품과 바닥 사이의 충돌 쌍을 필터링해 시작 자세에서 로봇이 흔들리는 현상을 줄입니다.

```bash
python 107_jdcobot200_load/load_jdcobot200.py
```

## 108 · JDCobot200 그리퍼 연동

[load_jdcobot200.py](../108_jdcobot200_gripper_setting/load_jdcobot200.py)는 PhysX의 mimic 제약과 오른쪽 관절 한계를 보정합니다. 왼쪽 손가락에 목표각을 주면 오른쪽이 반대 방향으로 따라갑니다. 화면 모드에서 열림(90°) → 닫힘(0°) → 열림을 반복합니다.

```bash
python 108_jdcobot200_gripper_setting/load_jdcobot200.py
```

## 109 · JDCobot200 TCP 표시

[load_jdcobot200.py](../109_jdcobot200_tcp/load_jdcobot200.py)는 108의 그리퍼 동작에 파란 TCP 점을 추가합니다. URDF의 `tcp_joint` 위치 오프셋을 그리퍼 링크의 로컬 좌표로 적용하므로, 임포트 중 고정 TCP 링크가 병합되어도 점이 그리퍼를 따라갑니다.

```bash
python 109_jdcobot200_tcp/load_jdcobot200.py
```

## 110 · JDCobot200 순기구학

- [load_jdcobot200.py](../110_jdcobot200_fk/load_jdcobot200.py)는 관절 슬라이더를 열고, 물리 스텝 이후 실제 관절각으로 계산한 TCP XYZ를 **`base_assembly` 기준 미터 단위**로 표시합니다.
- [jdcobot200_scene.py](../110_jdcobot200_fk/jdcobot200_scene.py)는 URDF 임포트, TCP 마커, 그리퍼 보정, 관절 드라이브와 슬라이더를 구성합니다.
- [jdcobot200_kinematics.py](../110_jdcobot200_fk/jdcobot200_kinematics.py)는 URDF에서 베이스부터 TCP까지 이어지는 관절 변환을 누적해 TCP 위치와 방향을 계산합니다.

```bash
python 110_jdcobot200_fk/load_jdcobot200.py
```

## 111 · JDCobot200 역기구학 슬라이더

- [run_ik.py](../111_jdcobot200_ik/run_ik.py)는 110의 로봇을 불러와 베이스 기준 TCP 목표 **X·Y·Z**와 그리퍼 슬라이더를 엽니다.
- [jdcobot200_ik.py](../111_jdcobot200_ik/jdcobot200_ik.py)는 SciPy의 최소제곱법과 110의 FK를 사용해 관절 한계 안에서 목표 위치에 해당하는 관절각을 찾습니다. 111의 슬라이더는 위치를 지정하며, 112에서는 같은 솔버에 TCP가 향할 방향도 전달합니다.
- [jdcobot200_ik_controls.py](../111_jdcobot200_ik/jdcobot200_ik_controls.py)는 IK 결과를 관절 드라이브에 적용하고 실제 TCP와 목표 오차를 표시합니다. 해를 찾지 못하면 마지막으로 적용한 관절 목표를 유지합니다.

```bash
python 111_jdcobot200_ik/run_ik.py
```

## 112 · JDCobot200 블록 집기

- [run_pick.py](../112_jdcobot200_block_pick/run_pick.py)는 그리퍼 열기 → 블록 위로 접근 → 내려가기 → 그리퍼 닫기 → 들어 올리기 순서로 실행합니다.
- [jdcobot200_pick.py](../112_jdcobot200_block_pick/jdcobot200_pick.py)는 테이블과 동적 블록을 배치하고, 111의 IK로 TCP를 아래로 향하게 유지하며 수직 경로를 따라 이동합니다. 양쪽 손가락의 드라이브에 반대 방향의 목표각을 보내 블록을 잡습니다. 들어 올린 뒤 세 차례 높이를 측정해 최소 상승량이 30mm 이상인지 확인합니다.

```bash
python 112_jdcobot200_block_pick/run_pick.py
python 112_jdcobot200_block_pick/run_pick.py --headless
```
