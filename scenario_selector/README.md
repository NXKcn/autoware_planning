# scenario_selector

## scenario_selector runnable

`scenario_selector runnable` is a node that switches trajectories from each scenario.

### Input And Output topics 输入输出topic

见app.json topic和消息类型

### Output TFs

None

### 参数

| Parameter                  | Type   | Description                                                                     |
| -------------------------- | ------ | ------------------------------------------------------------------------------- |
| `update_rate`              | double | timer's update rate                                                             |
| `th_max_message_delay_sec` | double | threshold time of input messages' maximum delay                                 |
| `th_arrived_distance_m`    | double | threshold distance to check if vehicle has arrived at the trajectory's endpoint |
| `th_stopped_time_sec`      | double | threshold time to check if vehicle is stopped                                   |
| `th_stopped_velocity_mps`  | double | threshold velocity to check if vehicle is stopped                               |

### Flowchart 运行流程

```plantuml
@startuml
title onTimer
start

:get current pose;

if (all input data are ready?) then (yes)
else (no)
  stop
endif

if (scenario is initialized?) then (yes)
else (no)
  :initialize scenario;
endif

:select scenario;

:publish scenario;

:extract scenario trajectory;

if (scenario trajectory is empty?) then (yes)
else (no)
  :publish trajectory;
endif

stop
@enduml
```

```plantuml
@startuml
title Scenario Transition
start

if (current_scenario is completed?\n()) then (yes)
else (no)
  stop
endif

' Empty
if (scenario is initialized?) then (yes)
else (no)
  if (is in lane?) then (yes)
    :set LaneDriving;
  else (no)
    :set Parking;
  endif

  stop
endif

' LaneDriving
if (current scenario is LaneDriving?) then (yes)
  if (is in parking lot & goal is not in lane?) then (yes)
    :set Parking;
    stop
  endif
endif

' Parking
if (current scenario is Parking?) then (yes)
  if (parking is completed and is in lane?) then (yes)
    :set LaneDriving;
    stop
  endif
endif

:continue previous scenario;

stop
@enduml
```

## 版本历史

- v1.0.0: 初始版本
- 后续版本将根据测试问题进行迭代优化；

## 注意事项

1. 代码逻辑与潍柴版本基本一致。
2. 在获取自车位置current_pose_时修改为直接Odometry获取（原始为通过current_pose_ = getCurrentPose()实现），经过测试结果一致；

## 待优化事项

1. 配置参数需要从配置文件切到CS