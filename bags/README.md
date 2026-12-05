# bags

ROS 2 bag은 용량이 커서 Git에 직접 넣지 않는다. 아래 중 하나로 평가자가 열 수 있게 한다.

1. Git LFS
2. 외부 스토리지(드라이브/S3) 링크 — 접근 권한 확인
3. 장비에서 재생 가능한 경로 + `ros2 bag info` 출력 첨부

## 필수

- `ros2 bag info` 출력
- 재생 명령 (`ros2 bag play ... --clock ...`)
- 토픽·시간 설정
- 회차 ID와 커밋 해시
- 다른 팀원의 재계산 결과

`docs/test-plan.md` §11의 표를 채운다.
