W=~/scratch/ws_team
OUT=~/scratch/team_render
D=/mnt/c/Users/cwq83/AppData/Local/Temp/claude/s/549141306347/scratchpad/render
source /opt/ros/humble/setup.bash
source $W/install/setup.bash
python3 $D/build_world.py $OUT/robot.sdf $OUT/robot_static.sdf $OUT/world.sdf || exit 1
export IGN_GAZEBO_RESOURCE_PATH=$W/parts/perception/synthetic_data/models:$IGN_GAZEBO_RESOURCE_PATH
ls $W/parts/perception/synthetic_data/models/hex_nut $W/parts/perception/synthetic_data/models/bolt
LIBGL_ALWAYS_SOFTWARE=1 ign gazebo -s -r $OUT/world.sdf > $OUT/gz.log 2>&1 &
GZ=$!
ros2 run ros_gz_bridge parameter_bridge /hero@sensor_msgs/msg/Image[ignition.msgs.Image \
  /parts@sensor_msgs/msg/Image[ignition.msgs.Image > $OUT/bridge.log 2>&1 &
BR=$!
timeout 150 python3 $D/grab.py $D /hero /parts
kill $BR $GZ 2>/dev/null
sleep 2
kill -9 $GZ 2>/dev/null
tail -5 $OUT/gz.log
