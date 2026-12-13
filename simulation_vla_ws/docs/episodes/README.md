# 버전별 대표 에피소드

학생 VLA 버전마다 교사 시연(학습 데이터)과 학생 시뮬 평가에서 에피소드 3개를 골라 손목 카메라 영상으로 묶었다. 버전별 변경과 결과는 [버전 기록](../versions/README.md), 전체 경과는 [회고](../2026-12-11-retrospective.md)에 있다.

- 고른 방법: 실행마다 캔, PET, 종이팩에서 1개씩 골랐다. 교사 시연은 성공한 시연을, 학생 평가는 실패율이 가장 높은 물품에서 실패 판 1개와 나머지 물품의 성공 판을 골랐다. 자세는 캔 누움, PET 세움, 종이팩 누움을 먼저 골랐고, 같은 조건이면 가장 앞 시드를 썼다. 그래서 영상은 대표 예시일 뿐이고, 성공률은 아래 표의 숫자로 본다.
- 영상: 손목 컬러 화면 256×144, 원래 10 Hz 프레임을 세 장마다 한 장씩 써서 7 fps(약 2배속)로 만들었다. 위 띠가 초록이면 성공, 빨강이면 실패다. 실패 이유 `not carried`는 들어 올린 뒤 물품이 손에 없었다는 뜻이다.
- 파일: `<버전>-teacher.gif`, `<버전>-student.gif`와 같은 이름의 `.mp4`. 고른 에피소드의 폴더, 지시문, 프레임 수는 [`clips.json`](clips.json)에 있다.
- 만든 도구: [`tools/episode_clips.py`](../../tools/episode_clips.py). 전체 에피소드(1,438개, 프레임 6.3 GB)는 작성자 PC의 `~/waffle_mpx/learning_runs/p3-all-versions-gallery.html`에서 [`tools/student_gallery.py`](../../tools/student_gallery.py)로 본다.
- 성공/전체는 영상을 뽑은 폴더의 `passed/`, `failed/`(교사는 `demos/`, `failed/`) 개수다. `SUMMARY.txt` 기준인 버전 기록의 숫자와 다를 수 있다(예: v12 버전 기록 43/53은 실물 규칙을 켠 평가).
- v1·v2는 평가 폴더 에피소드가 적어 뺐다. v1~v5 교사 시연 폴더는 남아 있지 않다. v11 학생은 끝까지 돈 시뮬 평가가 없어, 중단된 v11b 평가(3개, 모두 세운 물품)로 대신했다.

## v3 ~ v5b: 고정 SmolVLM2 + 행동 묶음 헤드

| 버전 | 학생 평가 |
|---|---|
| v3 (`p3-student-v3-eval`, 51/60) | ![v3 학생](v3-student.gif) |
| v4 (`p3-student-v4-eval`, 49/60) | ![v4 학생](v4-student.gif) |
| v5b (`p3-student-v5b-eval-align`, 10/20, 차체 정렬 시험) | ![v5b 학생](v5b-student.gif) |

## v6: 도킹 오차, 카펫 바닥

| | |
|---|---|
| 교사 (`p3-v6/seeds-100-199`, 268/268) | ![v6 교사](v6-teacher.gif) |
| 학생 (`p3-student-v6-eval`, 33/52) | ![v6 학생](v6-student.gif) |

## v7: 자세 분류 모드, DART 잡음, 물품 색 다양화

| | |
|---|---|
| 교사 (`p3-v7/seeds-100-199`, 281/296) | ![v7 교사](v7-teacher.gif) |
| 학생 (`p3-student-v7-eval`, 55/60) | ![v7 학생](v7-student.gif) |

## v8: 넓은 도킹 오차(3 cm, 9°), 학습하는 CNN 눈

| | |
|---|---|
| 교사 (`p3-v8/seeds-100-199`, 225/268) | ![v8 교사](v8-teacher.gif) |
| 학생 (`p3-student-v8-eval`, 40/54) | ![v8 학생](v8-student.gif) |

## v9: 10~25 cm 앞에서 인계, 학생이 주행까지

| | |
|---|---|
| 교사 (`p3-v9/seeds-100-109`, 27/30) | ![v9 교사](v9-teacher.gif) |
| 학생 (`p3-student-v9-eval`, 57/60) | ![v9 학생](v9-student.gif) |

## v10: 실물 같은 차체·바닥, 물품 없음 정지, 다양한 지시문

| | |
|---|---|
| 교사 (`p3-v10/seeds-100-109`, 30/30) | ![v10 교사](v10-teacher.gif) |
| 학생 still4 (`p3-student-v10-still4-eval`, 41/58) | ![v10 학생](v10-student.gif) |

## v11: 손목 컬러 + 정렬 깊이 + 앞 Pi 카메라, 실물 모델 장면

영상에는 손목 컬러 화면만 나온다. 깊이와 Pi 화면은 폴더에 `*_depth.png`, `*_pi.jpg`로 있다.

| | |
|---|---|
| 교사 (`p3-v11/seeds-100-109`, 28/29) | ![v11 교사](v11-teacher.gif) |
| 학생 v11b (`p3-student-v11b-eval`, 중단된 평가 3개) | ![v11b 학생](v11b-student.gif) |

## v12: Pi 드롭아웃, YOLO 자세 입력, 실물 차체 규칙, 인계 거리, 사진 텍스처

| | |
|---|---|
| 교사 (`p3-v12/seeds-100-109`, 29/30) | ![v12 교사](v12-teacher.gif) |
| 학생 (`p3-student-v12-eval`, 50/60) | ![v12 학생](v12-student.gif) |
