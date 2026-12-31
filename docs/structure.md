# 코드 구조: 어느 폴더가 무슨 일을 하나

처음 보는 사람이 「이걸 고치려면 어디를 열지」를 찾는 문서입니다. 2027년 1월 첫 주 기준입니다.

## 폴더마다 한 가지 책임

| 폴더 | 책임 | 여기 두지 않는 것 |
|---|---|---|
| `vision` | 사진 찍기, 물건 찾기, 새 물건 배우기 | 로봇 움직이기 |
| `calibration` | 카메라가 본 위치를 로봇 위치로 바꾸기, 로봇과 통신 | 화면 |
| `motion` | 이동 경로 만들고 검사하기 | 무엇을 집을지 정하기 |
| `gripper` | 열고 닫기, 신호 읽기, 손가락 자리 검사 | |
| `robot_sim` | 로봇 모양과 계산. 화면에 그리기와 거리 계산에 씀 | |
| `app` | 화면, 주문, 위의 것을 순서대로 부르기 | 사진이나 경로의 계산 |

## 주문 하나가 지나가는 길

```mermaid
flowchart LR
    W[화면<br>주문] -->|주문 번호, 물건| A[app<br>순서 정하기]
    A -->|찍어 줘| V[vision<br>물건 찾기]
    V -->|target.json<br>사진 속 위치| C[calibration<br>로봇 위치로]
    C -->|로봇 좌표 mm| M[motion<br>경로 만들고 검사]
    M -->|경유점| G[gripper, robot_io<br>움직이고 여닫기]
    G -->|신호, 걸린 시간| A
    A -->|다시 찍어 확인| V
```

## `app` 안의 파일

| 고치고 싶은 것 | 파일 |
|---|---|
| 주소(URL)와 작업 순서 | `app.py` |
| 경로를 만들고 로봇을 움직이는 순서 | `pick_engine.py` |
| 무엇을 어느 칸에 놓을지, 색과 크기 비교 | `job.py` |
| 주문 목록 | `orders.py` |
| 반복 시험 결과 | `repeat.py` |
| 로봇 몸과 부딪히는지 | `clearance.py` |
| 시간 기록 표 | `timing_report.py` |
| 오류 모음 | `error_log.py` |
| 사진 모음, 내보내기와 가져오기 | `transfer.py` |
| 화면에 돌려줄 한 줄 | `reply.py` |

## 의존 방향

**위에서 아래로만 부르는 것**이 목표입니다. 아래가 위를 부르면, 화면을 고쳤을 때 인식이 깨질 수 있습니다.

```mermaid
flowchart TD
    app --> vision & motion & gripper & calibration & robot_sim
    motion --> calibration & robot_sim
    gripper --> calibration
    vision --> robot_sim
    vision -. "아직 남은 거꾸로 된 화살표<br>(app/job.py)" .-> app
```

남은 하나는 `vision/pick_target.py`와 `vision/learn.py`가 물건 목록과 색 비교를 쓰려고 `app/job.py`를 부르는 것입니다. 색과 크기 비교를 `vision`으로 내리면 풀리지만, **물건을 알아보는 핵심이라 실제 사진과 로봇으로 다시 확인할 수 있을 때** 합니다.
