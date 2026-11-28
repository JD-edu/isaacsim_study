# SO-101의 Lula IK와 미분 IK

프로젝트 루트에서 `isaac_env`를 실행한 뒤 아래 명령으로 실습합니다. 화면 없이 결과를 확인하려면 각 명령 끝에 `--headless`를 붙입니다.

```bash
python 104_forward_kinematics/run_fk.py
python 105_inverse_kinematics/run_ik.py
python 106_block_pick/run_pick.py
```

104에서는 슬라이더로 자세를 바꾸면서 실제 관절각을 읽고, Lula가 계산한 그리퍼 끝 위치를 USD 월드 좌표와 비교합니다. 초록색 마커는 FK 계산 위치입니다. 105에서는 주황색 마커로 표시한 목표점 세 곳에 위치 IK를 적용합니다. 106에서는 블록을 집는 방향을 추가하고, 닫힌 그리퍼가 접촉으로 블록을 들어 올리는지 확인합니다.

| | Lula 위치 IK | 미분 IK |
|---|---|---|
| 입력 | 그리퍼 끝의 목표 XYZ와 선택적 방향 | 현재 끝 위치·자세, 목표 또는 증분, 현재 관절각과 자코비안 |
| 한 번의 호출 결과 | 목표에 도달할 관절 자세와 수렴 여부 | 다음 제어 스텝에서 사용할 관절 변화량 또는 관절 목표 |
| 시간 처리 | 풀이 이후 관절 궤적을 만들어 실행 | 현재 상태를 다시 읽으면서 매 스텝 재계산 |
| 사용 예 | 접근·집기·상승 등 고정 경유점 | 조이스틱을 이용한 끝점 조작, 매 프레임 목표 추종 |

Lula는 현재 관절각을 초기값으로 사용해 목표에 맞는 관절 자세를 풉니다. 105는 수렴한 관절 목표까지 보간하고, 실제 TCP의 위치 오차를 출력합니다. 106도 Lula로 경유점을 풀며, 보간 경로는 관절 공간 기준입니다. 직선 TCP 경로나 충돌 회피가 필요하면 별도로 경로를 검사하거나 계획해야 합니다. [Isaac Sim 5.1 Lula IK](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/manipulators/concepts/kinematics_solver.html)

미분 IK는 현재 자세 주변의 자코비안으로 작은 끝점 오차를 관절 변화로 바꿉니다. Isaac Lab의 DLS 방식은 특이점 부근에서 큰 관절 변화가 생기는 것을 줄이는 데 쓰입니다. MuJoCo의 Mink를 매 스텝 호출하던 방식과 비슷한 사용 패턴이며, 제약과 작업을 표현하는 방법은 구현마다 다릅니다. [Isaac Lab 미분 IK](https://isaac-sim.github.io/IsaacLab/v2.2.0/source/overview/core-concepts/motion_generators.html)

이 예제의 Lula 설정은 팔 관절 5개를 사용합니다. 그리퍼 개폐는 106에서 독립적으로 명령합니다. 목표 방향을 추가하면 위치만 지정했을 때보다 도달 가능한 범위가 줄어들 수 있습니다.
