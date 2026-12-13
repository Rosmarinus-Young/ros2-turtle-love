# ros2-turtle-love

基于 **ROS 2 Humble** 与 `turtlesim` 的双海龟协同心形轨迹绘制功能包（`turtle_love`）。

## 功能概述

- `turtle_love/heart_geometry.py`：心形参数方程、切向角近似与左右半心航点生成。
- `turtle_love/turtle_drawer.py`：单侧半心绘制节点（`love_drawer_left` / `love_drawer_right`），基于 25 Hz 分层比例控制实现航点跟踪与有限状态机（`WAIT → DRAW → WAIT_HOME → HOME → END`）。
- `turtle_love/love_coordinator.py`：协同调度节点（`love_coordinator`），通过 `SingleThreadedExecutor` 同步完成清屏、生成与定位服务调用，并以 10 Hz 话题广播 `draw` / `home` 命令实现双龟协同。
- `launch/turtle_love.launch.py`：一键启动 `turtlesim`、左右绘制节点及延后 2 s 启动的协调节点。

## 编译与运行

```bash
mkdir -p ~/turtle_love_ws/src
cd ~/turtle_love_ws/src
git clone https://github.com/Rosmarinus-Young/ros2-turtle-love.git turtle_love

cd ~/turtle_love_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select turtle_love
source install/setup.bash

# 一键启动
ros2 launch turtle_love turtle_love.launch.py
```
