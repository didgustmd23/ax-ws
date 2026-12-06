# 이종수 W4 · C1 상자 검출 학습

2026-11-23 기준 `a5e157d`의 수집기와 학습기로 0.2 m 갈색 상자 한 종을 학습했다. 로컬 결과물은 `vision_models/box_w4_textured/weights/last.pt`다. 가중치와 전체 데이터는 작업공간의 Git 제외 경로에 보관한다. [학습·평가 수치와 가중치 SHA-256](evaluation.json)

## 학습과 가중치 선택

텍스처 창고 월드에 시험 상자를 놓고 RGB-D 카메라 시점을 바꾸어 640×480 영상과 YOLO 라벨 120쌍을 수집했다. 학습 80장은 양성 64장·음성 16장, 검증과 평가 각 20장은 양성 16장·음성 4장이다. 평가용 카메라 각도는 학습에서 제외했다. 영상 디코딩, 파일명 대응, 라벨 좌표 및 경계 범위를 검사했고 동일 픽셀 영상의 중복은 0건이었다. 학습 영상 16장의 박스 표시도 확인했다.

YOLO11n 사전 학습 가중치에서 CPU·320 px·batch 8·seed 42로 학습했다. 최대 30 epoch 중 조기 종료로 11 epoch를 마쳤다. 실제 C1 노드의 confidence 0.25, 정답과 검출 상자의 일치 기준 IoU 0.5에서 두 가중치를 **검증 20장**으로 비교했다. 학습기가 저장한 `best.pt`는 정검출 16·오검출 50·미검출 0, `last.pt`는 정검출 16·오검출 0·미검출 0이었다. 이 기준으로 11번째 epoch의 `last.pt`를 사용했다.

| 선택한 가중치의 평가 | 양성·음성 영상 | mAP50 | mAP50–95 | 정검출 | 오검출 | 미검출 |
|---|---:|---:|---:|---:|---:|---:|
| 처음 분리한 평가 세트 | 16·4 | 0.995 | 0.811 | 16 | 0 | 0 |
| 가중치 선택 후 상자 위치와 seed를 바꿔 새로 수집한 평가 세트 | 24·6 | 0.995 | 0.831 | 24 | 3 | 0 |

별도 평가의 세 오검출은 상자가 있는 영상에서 나온 여분의 검출이다. 해당 세트의 고정 문턱값 precision은 88.9%, recall은 100%다. 두 평가 모두 같은 시뮬레이터와 같은 상자를 사용했다. 다종 물품·여러 물품이 겹친 장면·실물 환경의 성능은 추가 평가가 필요하다.

## 로봇 카메라 확인

별도 격리 Gazebo에서 정지한 `robot_2`의 B1 `front_rgbd/processed/image`를 C1에 연결했다. B1 색·깊이 영상과 C1 `Detection2DArray`의 정수 stamp 및 `robot_2/front_rgbd_optical_frame`이 일치하는 표본을 대조했다. 배경 표본은 검출 0개였다. 로봇 앞 world `(-5.0, -0.10, 0.10)`에 시험 상자를 추가한 표본에서 `box` 1개, confidence 0.768이 나왔다. 배경과 비교해 깊이가 0.15 m 이상 가까워진 연결 성분의 경계 상자와 검출의 IoU는 0.705였다. 이 값은 한 장면의 근사 비교다. [실제 로봇 카메라 입력 표본](robot2-front-rgbd.jpg)

## 재현

ROS 시험을 SIGTERM으로 종료할 때 관측된 C1 노드의 `ExternalShutdownException`을 처리했다. 같은 가중치로 노드를 재실행한 뒤 SIGTERM을 보냈고 종료 코드 0, 빈 오류 로그를 확인했다.

아래 명령은 ROS Jazzy와 `tools/setup_vision.sh`의 가상환경이 있는 Ubuntu 작업공간 루트 기준이다. 기존 결과를 보존하려면 출력 경로에 새 이름을 쓴다. Gazebo와 수집 터미널은 동일한 격리 파티션을 사용한다.

```bash
# 터미널 1
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=ax_w4_c1_reproduce
export GZ_SIM_RESOURCE_PATH="$PWD/src:${GZ_SIM_RESOURCE_PATH:-}"
gz sim -r -s --headless-rendering src/ax_description/worlds/planned/ax_warehouse.world
```

```bash
# 터미널 2
source /opt/ros/jazzy/setup.bash
source .venv-vision/bin/activate
export GZ_PARTITION=ax_w4_c1_reproduce
gz service -s /world/ax_test/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 --req "sdf_filename: \"$PWD/docs/evidence/w4_c1/test_box.sdf\""
python tools/collect_box_dataset.py --output vision_data/box_w4_textured \
  --train 80 --val 20 --test 20 --seed 20261123
python tools/train_box_detector.py --data vision_data/box_w4_textured/data.yaml \
  --output vision_models/box_w4_textured --epochs 30 --threads 4 --imgsz 320
```

별도 평가 수집에서는 새 격리 월드에서 시험 상자의 초기 world 좌표를 `(-1.50, 0.25, 0.11)`로 지정하고 `--train 5 --val 5 --test 30 --seed 20261124`를 사용했다. 이 중 test 30장만 평가했다. 처음 시도한 텍스처 경로 누락 실행은 수집 중 서비스 timeout으로 중단돼 학습·평가에서 제외했다.

로봇 시뮬레이터와 B1이 같은 ROS domain에서 실행 중일 때 사용한 C1 명령은 다음과 같다.

```bash
python src/ax_perception/scripts/object_detection.py --weights vision_models/box_w4_textured/weights/last.pt \
  --ros-args -r __ns:=/ax/robot_2 -p use_sim_time:=true \
  -p input_topic:=sensors/front_rgbd/processed/image -p camera_frame:=robot_2/front_rgbd_optical_frame
```
