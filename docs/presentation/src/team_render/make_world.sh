set -e
W=~/scratch/ws_team
OUT=~/scratch/team_render
mkdir -p $OUT
source /opt/ros/humble/setup.bash
source $W/install/setup.bash
SHARE=$(ros2 pkg prefix dofbot_description)/share
xacro $W/src/mm_description/urdf/mm_robot.urdf.xacro use_vj:=false fix_gripper:=true > $OUT/robot.urdf
sed -i "s#package://#file://$SHARE/#g" $OUT/robot.urdf
ign sdf -p $OUT/robot.urdf > $OUT/robot.sdf
grep -c '<link' $OUT/robot.sdf
grep -o 'file://[^<]*' $OUT/robot.sdf | head -3
