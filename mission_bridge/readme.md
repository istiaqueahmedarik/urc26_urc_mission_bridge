
terminal-01
rm -rf  build install log
colcon build --packages-select mission_bridge --symlink-install
source install/setup.bash
ros2 run mission_bridge mission_controller

terminal-2
cd urc_mission_bridge/mission_bridge
source install/setup.bash
ros2 run mission_bridge goto_goal
kaj kore nah 
cd mission_bridge python  goto_goal.py

forgetting the value of thetea
ros2 topic list | grep mavros 
/mavros/global_position/global --> current_gps_position
ros2 topic echo /mavros/global_position/compass_hdg -- -> heading from compass 
# 1. Is MAVROS running?
ros2 node list | grep mavros

# 2. Are MAVROS topics publishing?
ros2 topic list | grep mavros
ros2 topic hz /mavros/global_position/global
ros2 topic hz /mavros/global_position/compass_hdg

# 3. Is your node running?
ros2 node list | grep go_to_goal

# 4. Is your node subscribed?
ros2 node info /go_to_goal

# 5. Echo topics to see data
ros2 topic echo /mavros/global_position/global
ros2 topic echo /mavros/global_position/compass_hdg
ros2 launch mavros apm.launch



