#!/bin/bash
# Kill all VINS ROS nodes (use before/after every launch run).
# Match node executables by install path: this can never match this script,
# the invoking shell, or a "ros2 launch vins_estimator ..." command line
# (a plain "pkill -f vins_estimator" would kill all of those too).
pids=$(pgrep -f "install/(vins_data_player|feature_tracker|vins_estimator|pose_graph|benchmark_publisher)/lib")
if [ -n "$pids" ]; then
    echo "killing: $pids"
    kill -9 $pids 2>/dev/null
else
    echo "no vins processes running"
fi
