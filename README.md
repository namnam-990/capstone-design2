# 해양누리 자율운항 캡스톤

[GitHub 제출 저장소](https://github.com/namnam-990/capstone-design2)

최종 모델은 `TP_margin_vrx.slx`다. WAM-V가 게이트 6쌍과 WP1을 지나 표식이 지정된 베이에 횡이동으로 도킹한다. 이어서 세 색 부표 선회, WP2 정지, 장애물 회피, 종료 게이트를 연속 수행한다.

## 실행 환경

- WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Garden과 VRX. 기본 VRX 설치 경로는 `~/vrx_ws/install`이다.
- WSL에 Python NumPy, OpenCV, ROS의 `cv_bridge`, `sensor_msgs_py`, `ros_gz_interfaces`가 필요하다.
- Windows MATLAB R2024b, Simulink, Stateflow, ROS Toolbox가 필요하다.
- 월드와 WAM-V 설정은 제공된 강의자료에서 필요한 파일을 `course/`에 담았다. VRX 모델과 Gazebo Fuel 자산은 설치 환경에서 불러온다.

## ROS 2와 Gazebo 실행

1. WSL에서 이 README가 있는 폴더로 이동한다.
2. 다음 명령으로 월드와 인지 노드를 실행한다.

   ```bash
   bash run_all.sh
   ```

3. Gazebo에 배가 출발선에 나타날 때까지 기다린다. 기본 ROS 도메인은 **7**, Gazebo 파티션은 **capstone_full**이다. 첫 전진 추력 명령이 들어오면 시작 잠금이 자동으로 풀린다.
4. 종료하려면 별도 WSL 터미널의 같은 폴더에서 `bash stop.sh`를 실행한다. 실행 시 파티션을 지정했다면 종료할 때도 같은 `GZ_PARTITION`을 사용한다.

## Simulink 실행

Windows MATLAB에서 이 폴더를 현재 폴더로 열고 `TP_margin_vrx.slx`를 연 다음 **Run**을 누른다. 같은 동작을 아래 명령으로 시작하면 자동 판정과 항적도 남는다.

```matlab
run_full('vrx',[],'margin')
```

Simulink의 ROS 네트워크 프로필은 도메인 **7**을 사용한다. 도킹 표식의 기본값은 초록 원형이다. 실행 전 `setappdata(0,'TP_dock_identity',1)`은 파랑 네모, 값 `3`은 빨강 삼각형이다. 기본값으로 돌아가려면 `rmappdata(0,'TP_dock_identity')`를 실행한다.

Gazebo 없이 확인하려면 `run_full('offline',[],'margin')`을 실행한다. 제공된 모델 원본에서 최종 모델을 다시 만들려면 `build_all`을 실행한다.

## 파일별 기능

| 파일 | 기능 |
|---|---|
| `TP_margin_vrx.slx`, `TP_margin_offline.slx` | VRX용 최종 모델과 오프라인 비교 모델 |
| `run_all.sh`, `stop.sh` | 월드·인지·기록 시작과 세션 단위 종료 |
| `run_full.m`, `setup.m` | 전 코스 실행·검증, 공통 항로와 모델 파라미터 |
| `build_all.m`, `build_models.m`, `build_dock.m`, `build_full.m`, `build_fast.m`, `build_tuned.m`, `build_margin.m` | 강의자료 모델에서 최종 모델을 단계별로 재생성 |
| `gate_observer.py`, `dock_observer.py`, `mission_observer.py` | 카메라로 게이트·표식·부표 인지, 라이다 거리 및 Gazebo 타이밍 기록 |
| `tp_dock_control.m`, `tp_control.m` | Simulink에서 호출하는 속도·선수각 제어 코드 |
| `tp_fast_cmd.m`, `tp_tail_cmd.m`, `tp_tuned_cmd.m` | 탐색 선회와 장애물 구간의 지령 계산 |
| `tp_*_route.m`, `tp_*_ready.m`, `tp_dock_target.m` | 모드별 경로·도착 판정·도킹 목표 |
| `tp_buoy_angle.m`, `tp_match_bay.m` | 선회 각도 측정과 카메라 방위에 따른 도킹 베이 선택 |
| `tp_auto_init.m`, `tp_dock_init.m`, `tp_dock_setup.m`, `tp_full_init.m`, `tp_course_folder.m` | 초기화, ROS 연결, 도크 설정, 강의자료 경로 |
| `tp_full_gcs.m` | 위성지도·항적·현재 모드와 실시간 제어 플롯 |
| `course/` | 수업에서 제공한 월드·센서 설정과 모델 원본 중 실행 및 재생성에 필요한 파일 |
| `Capstone_Presentation.pptx`, `VRX_Full_Run.mp4` | 5분 발표자료와 최종 주행 녹화 |
| `evidence/` | 제출 영상과 대응하는 결과 수치·항적·접촉 기록 |

실행 중 생성되는 파일은 `results/`에 저장한다. `results/margin_vrx.json`에는 임무 판정·RMS가, `results/margin_run/world_time.json`에는 종료 게이트 통과와 정지의 Gazebo 시각이 남는다. 로그·캐시·시험 중간 파일은 Git 추적에서 제외한다.

제출 영상의 주행은 Gazebo 시각 **422.6초**에 종료 게이트를 통과했고 **426.5초**에 게이트 밖에 정지했다. 접촉과 경계 이탈은 0건, 전진속도 RMS는 **0.0780 m/s**, 도킹 횡속도 RMS는 **0.1391 m/s**였다.

강의자료 원본은 [Capstone-Design](https://github.com/wkyouncnu/Capstone-Design)에 있다. 이번 제출의 모델과 제어·인지 코드는 WAM-V·월드 설정을 바탕으로 작성했다.
