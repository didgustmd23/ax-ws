# ax_e3

E3 W6의 독립 구현 범위인 추론 출력 어댑터를 제공한다.

- E1 planning validator를 재사용해 AgentPlan 초안을 검증한다.
- 신뢰된 sender/session/generation 메타데이터는 외부 인증 경로에서 주입한다.
- 인증되지 않은 입력은 fail-closed로 거부한다.
- 결과는 AgentProposal 또는 AgentPlan 데이터로만 반환하며 직접 작동하지 않는다.

SROS2 자격증명 배포, 실제 LLM 전송, D4 수신 노드 연결은 팀 공통 선행 작업으로 별도 통합해야 한다.


## 빌드·의존성 설치

E3는 ROS 2 Jazzy의 시스템 Python에서 빌드한다. WSL에서 Windows venv 경로를
`PYTHONPATH`에 남겨 두면 NumPy·ROS Python 모듈이 섞일 수 있으므로 다음처럼
환경을 초기화한다.

```bash
export PATH=/opt/ros/jazzy/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH PYTHONPATH PYTHONHOME
unset CPATH CPLUS_INCLUDE_PATH C_INCLUDE_PATH LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --build-base build_nosym --install-base install_nosym
source install_nosym/setup.bash
```

E3의 `jsonschema`는 `package.xml`의 `python3-jsonschema`와 `setup.py`의
`jsonschema`로 선언한다. 인증되지 않은 Agent 입력과 실제 LLM 연결 실패는
기존 안전 계약에 따라 fail-closed로 처리한다.
