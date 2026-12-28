# usage: ros_tour.sh DOMAIN OVERLAY LOG
export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; source install/setup.bash; source $2/install/local_setup.bash; log=$3
echo "planner: $(ros2 pkg prefix nav_planner)" > $log
ros2 launch nav_bringup sim.launch.py > $log.launch 2>&1 & pid=$!
python "$TOUR/record.py" $log.npy >> $log & rec=$!
gtimeout 80 ros2 run nav_bringup goal_tour $TOUR/tour.yaml >> $log 2>&1; kill -INT $rec; wait $rec
pkill -INT -P $pid; kill -INT $pid; sleep 2; pkill -9 -P $pid; kill -9 $pid 2>/dev/null; true
