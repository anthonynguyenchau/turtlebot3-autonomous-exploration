#!/usr/bin/env bash

# ROS 2 Humble
source /opt/ros/humble/setup.bash

# Package safety hiện tại
if [[ -f "$HOME/turtlebot3_ws/install/setup.bash" ]]; then
    source "$HOME/turtlebot3_ws/install/setup.bash"
fi

# Workspace dự án sau khi đã build
if [[ -f "$HOME/tb3_auto_mapping_ws/install/setup.bash" ]]; then
    source "$HOME/tb3_auto_mapping_ws/install/setup.bash"
fi

# Cô lập mô phỏng khỏi TurtleBot3 thật
export ROS_DOMAIN_ID=31
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export TURTLEBOT3_MODEL=burger

unset FASTRTPS_DEFAULT_PROFILES_FILE
unset ROS_DISCOVERY_SERVER

# Cấu hình đồ họa đã chạy thành công
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
export GALLIUM_DRIVER=llvmpipe
export CYCLONEDDS_URI="file://$HOME/tb3_auto_mapping_ws/src/tb3_auto_mapping/config/cyclonedds_sim.xml"
