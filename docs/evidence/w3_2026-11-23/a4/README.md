# W3 robot_2 주행 차단 확인 자료

2026-11-23 22:25 KST에 시작한 Gazebo 실행이다. A4 게이트 PID는 1375, 보호 팔 서버 PID는 1376이다. B2 초기 자세는 map `(0, 0, 0)`이었다.

| 전달 자료 | 파일 |
|---|---|
| `/ax/robot_2/safety/actuation_state` 원본 | [revision 679, sim time 16.580 s](../map-fixed-a4.txt) |
| A4 게이트 및 보호 팔 서버의 ROS 프로세스 로그 | [게이트](gate.txt) · [보호 팔](protected-arm.txt) |
| 상위 launch 프로세스 및 PID | [launch.log 원본](launch.txt) |
| 당시 A4 게이트에 전달된 launch 임시 YAML | [게이트 인자](gate-launch-overrides.yaml) |
| 공통 설정 및 AX_2 정지 판정 파일 | [공통 설정](../../../../src/ax_safety/config/safety_limits.yaml) · [AX_2 설정](../../../../src/ax_safety/config/stop_evidence_ax2.yaml) |

## 당시 실행 명령

Ubuntu 24.04 WSL에서 다음 명령으로 A4/B4와 시뮬레이터를 시작했다.

```bash
cd ~/ax-w3-20261123
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=183 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ax_w3_d1_activate_20261123
ros2 launch ax_control simulation.launch.py gui:=false robot_ids:=robot_2 safety:=true \
  safety_stop_evidence_files:=robot_2="$PWD/src/ax_safety/config/stop_evidence_ax2.yaml"
```

같은 도메인에서 B1, B2, Nav2를 별도로 실행했다. B3 또는 D2/D3 실행 단계는 이 시험에 포함되지 않았다. A4 상태는 다음 명령으로 한 번 수집했다.

```bash
ros2 topic echo --once --qos-durability transient_local /ax/robot_2/safety/actuation_state
```

## 관측과 설정

원본 표본은 `valid=true`, `state=4 (STOPPED)`, `drive_allowed=false`, `arm_allowed=false`였다. 로봇은 정지 상태였고 실행기는 이동 목표를 보내지 않았다.

| block_reasons 원문 | 해당 실행에서 확인한 내용 |
|---|---|
| `SAFETY_STOP` | A4의 B4 입력 최신성·유효성 검사에서 사용할 수 있는 안전 상태가 없었다. 이 회차에는 같은 시각의 B4 메시지를 저장하지 않아 세부 원인은 미확정이다. |
| `TRAVEL_POSE_UNVERIFIED` | `travel_envelope_verified=false`이고 로봇별 주행 자세 파일을 지정하지 않았다. |
| `HANDOFF_LOCK` | 게이트에 전달된 `operational_permits_verified=false`. 실제 인계 진행 여부를 나타내는 측정값은 없다. |
| `SIMULATION_DRIVE_DISABLED` | 게이트에 전달된 `enable_simulation_drive=false`. 상위 launch의 `safety:=true`는 A4/B4 노드를 띄우는 인자다. |

AX_2 파일의 `stop_arm_presence=absent`에 따라 차체 정지는 odom으로 판정했다. 공통 설정의 정지 기준은 선속도 0.01 m/s, 각속도 0.02 rad/s, 유지 시간 0.5초다. 표의 플래그는 보존된 launch 인자에서, 정지 기준은 설치본과 일치하는 공통 설정 파일에서 확인했다. 이 실행에서 전체 런타임 파라미터 덤프는 수집하지 않았다.
