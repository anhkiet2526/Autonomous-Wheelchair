# Serial → ROS 2 → RViz2

ROS 2 Humble. Arduino dùng /dev/ttyUSB0 mặc định. Với xG26, sửa
serial_port trong src/wheelchair_description/urdf/wheelchair_real.urdf.xacro
theo cổng thực tế, thường là /dev/ttyACM0.

Cổng Serial chạy 115200 baud. Mỗi dòng có dạng ODOM,x,y,theta và kết thúc
bằng xuống dòng. x và y dùng mét, theta dùng radian.

Giải nén và chạy từ thư mục chứa src:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
ros2 launch wheelchair_bringup wheelchair_real.launch.py
```

Kiểm tra ở terminal khác đã nạp ROS 2 Humble:

```bash
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

RViz2 mở cùng launch và dùng Fixed Frame odom. Đóng Serial Monitor trước
khi chạy launch để plugin đọc được cổng.
dfdfdfff
source /opt/ros/humble/setup.bash

ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$HOME/Autonomous-Wheelchair/config/wheelchair_slam.yaml" \
  use_sim_time:=false
  
  
  cd ~/Autonomous-Wheelchair
source /opt/ros/humble/setup.bash

colcon build --symlink-install --packages-select wheelchair_bringup
source install/setup.bash

ros2 launch wheelchair_bringup wheelchair_real.launch.py \
  mapping:=true \
  database_path:=/home/anhkiet/.ros/wheelchair_rtabmap_scan_test.db


mkdir -p "$HOME/Autonomous-Wheelchair/maps"
xdg-open "$HOME/Autonomous-Wheelchair/maps"

source /opt/ros/humble/setup.bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$HOME/Autonomous-Wheelchair/maps/map_walls.yaml"

  source /opt/ros/humble/setup.bash
ros2 lifecycle set /map_server configure && \
ros2 lifecycle set /map_server activate && \
rviz2
