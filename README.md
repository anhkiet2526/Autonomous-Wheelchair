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
  database_path:=/home/anhkiet/.ros/map_c_resume_20261210_175122.db
  
  
  
  
  ros2 launch wheelchair_bringup wheelchair_real.launch.pysource /opt/ros/humble/setup.bash
cd ~/Autonomous-Wheelchair

ros2 launch nav2_bringup bringup_launch.py \
  slam:=False \
  use_sim_time:=False \
  autostart:=True \
  map:="$PWD/maps/map_site_c.yaml" \
  params_file:="$PWD/config/nav2_params.yaml"
  
  
  source /opt/ros/humble/setup.bash




ros2 topic echo /clicked_point --once


ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  '{goal: {header: {frame_id: map}, pose: {position: {x: 14.025985717773438, y: -1.821626901626587}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}'
  
  
  
  
      'args': (
                '--Rtabmap/DetectionRate 2 '
                '--Rtabmap/LoopThr 0.11 '
                '--RGBD/NeighborLinkRefining true '
                '--Mem/IncrementalMemory true '
                '--RGBD/CreateOccupancyGrid true '
                '--Reg/Strategy 0 '
                '--Grid/Sensor 0 '
                '--Grid/FromDepth false '
                '--Grid/RayTracing true '
                '--Grid/3D false '
                '--Grid/NoiseFilteringRadius 0 '
                '--Grid/MinClusterSize 10'
            ),
