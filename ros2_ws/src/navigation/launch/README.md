# launch

`navigation.launch.py`는 Nav2 bringup을 감싼 골격이다.
`params_file`과 `map`을 반드시 인자로 넘겨야 한다. 없으면 명확한 오류로 멈춘다.

```bash
ros2 launch navigation navigation.launch.py \
  params_file:=/abs/path/nav2_params.yaml \
  map:=/abs/path/common_map_v1.yaml
```

랩에서 받은 launch/params가 있으면 그대로 우선 사용하고, 이 파일은 통합 실행용으로만 쓴다.
