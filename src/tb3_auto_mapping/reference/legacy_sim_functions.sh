# ===== TB3 LEGACY WORKING SIMULATION =====

_tb3_sim_env () 
{ 
    source /opt/ros/humble/setup.bash;
    if [[ -f "$HOME/turtlebot3_ws/install/setup.bash" ]]; then
        source "$HOME/turtlebot3_ws/install/setup.bash";
    fi;
    local safety_prefix="$HOME/turtlebot3_ws/install/tb3_safety";
    if [[ -d "$safety_prefix" ]]; then
        export AMENT_PREFIX_PATH="$safety_prefix:${AMENT_PREFIX_PATH:-}";
        export PYTHONPATH="$safety_prefix/lib/python3.10/site-packages:${PYTHONPATH:-}";
    fi;
    export ROS_DOMAIN_ID=31;
    export ROS_LOCALHOST_ONLY=1;
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp;
    export TURTLEBOT3_MODEL=burger;
    unset FASTRTPS_DEFAULT_PROFILES_FILE;
    unset ROS_DISCOVERY_SERVER
}

_tb3_sim_graphics () 
{ 
    export LIBGL_ALWAYS_SOFTWARE=1;
    export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe;
    export GALLIUM_DRIVER=llvmpipe
}

tb3_sim_gazebo () 
{ 
    _tb3_sim_env;
    _tb3_sim_graphics;
    ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
}

tb3_sim_rviz () 
{ 
    ( _tb3_sim_env;
    _tb3_sim_graphics;
    rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true )
}

tb3_sim_slam_fast () 
{ 
    _tb3_sim_env;
    local params="$HOME/tb3_slam_params/mapper_fast_stable.yaml";
    if [[ ! -f "$params" ]]; then
        echo "Missing tuned SLAM parameters: $params";
        return 1;
    fi;
    ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$params"
}

tb3_sim_nav2_safe () 
{ 
    _tb3_sim_env;
    local params="$HOME/tb3_nav2_params/responsive_nav2.yaml";
    if [[ ! -f "$params" ]]; then
        params="$HOME/tb3_nav2_params/clean_nav2.yaml";
    fi;
    if [[ ! -f "$params" ]]; then
        params="/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml";
    fi;
    ros2 launch tb3_safety safe_navigation_launch.py use_sim_time:=true autostart:=true params_file:="$params"
}
export CYCLONEDDS_URI="file://$HOME/tb3_auto_mapping_ws/src/tb3_auto_mapping/config/cyclonedds_sim.xml"
