#!/bin/bash
export ROS_DOMAIN_ID=0

echo "[RM] Starting Autoaim..."
cd /home/ubuntu/autoaim/RM_Vision_2027 || exit 1
./build/sentry_multithread ./configs/sentry_example.yaml &
AUTOAIM_PID=$!
echo "[RM] Autoaim PID: $AUTOAIM_PID"
sleep 10
if ! kill -0 "$AUTOAIM_PID" 2>/dev/null; then
    echo "[RM] Autoaim failed to start!"
    exit 1
fi

source /opt/ros/jazzy/setup.bash || exit 1
source /home/ubuntu/Navigation-2027/ros_ws/install/setup.bash || exit 1
export ROS_DOMAIN_ID=0
MAP_NAME="room_202611013"
BRINGUP="/home/ubuntu/Navigation-2027/ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup"
NAV_PID=""

cleanup() {
    trap - SIGINT SIGTERM
    echo "[RM] Stopping services..."
    if [ -n "$NAV_PID" ]; then
        kill -INT "$NAV_PID" 2>/dev/null || true
    fi
    kill -TERM "$AUTOAIM_PID" 2>/dev/null || true
    wait 2>/dev/null || true
    exit 0
}
trap cleanup SIGINT SIGTERM

# rm.service owns this launch. Open desktop RViz separately with rviz_launch.py.
while true; do
    echo "[RM] Starting Navigation..."
    ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
        world:="$MAP_NAME" \
        slam:=False \
        map:="$BRINGUP/map/reality/$MAP_NAME.yaml" \
        prior_pcd_file:="$BRINGUP/pcd/reality/$MAP_NAME.pcd" \
        params_file:="$BRINGUP/config/reality/nav2_params.yaml" \
        use_robot_state_pub:=True \
        use_goal_decision:=True \
        use_rviz:=False &
    NAV_PID=$!
    echo "[RM] Navigation PID: $NAV_PID"
    wait "$NAV_PID"
    EXIT_CODE=$?
    NAV_PID=""
    echo "[RM] Navigation exited, code=$EXIT_CODE"
    echo "[RM] Restarting Navigation in 5 seconds..."
    sleep 5
done
