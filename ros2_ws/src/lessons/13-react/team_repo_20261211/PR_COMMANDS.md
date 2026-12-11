# 팀 저장소: 워크스페이스 교체 → push → PR (12-11, 사용자 실행)

순서대로 실행합니다. 하나라도 "멈춤"이 나오면 거기서 멈추고 Claude에게 알려 주세요.

1. (끝남, 6d709e8) 「VLA 261211 4 - 미션」 commit_all.sh.
2. 워크스페이스 교체(커밋 3개: 팀원 명령서·설정 파일 추가 → on_ros2_ws/src를 ros2_ws/src로·**기존 ros2_ws/src 67파일 삭제**(팀 패키지 7개, git 기록엔 남음) → artifacts COLCON_IGNORE)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/team_repo_20261211/restructure_main.sh
```
3. push
```bash
cd ~/git/team/Lv3_M-O_Assignment && git push origin feature/on_ros2_ws
```
4. main으로 합치는 PR
```bash
cd ~/git/team/Lv3_M-O_Assignment && gh pr create --repo visualkhh/Lv3_M-O_Assignment --base main --head feature/on_ros2_ws --title "feat: 팀 정책 채택 — 워크스페이스를 ros2_ws/src로 교체하고 main에 합침" --body-file ~/waffle-mpx-lyrical/lessons/13-react/team_repo_20261211/PR_BODY.md
```

PR은 merge하지 않습니다. 팀 검토 뒤 팀이 합칩니다(Lv3).
