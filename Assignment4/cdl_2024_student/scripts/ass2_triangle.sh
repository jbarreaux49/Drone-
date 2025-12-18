SESSION_NAME="apriltag_test"
ROS_NAMESPACE="tello"
BAGFILE="/home/student/cdl_2024_student/bags/ass3_triangle_path.bag"

if tmux has-session -t $SESSION_NAME 2>/dev/null; then
  echo "Session $SESSION_NAME existe déjà. Attachement..."
  tmux attach-session -t $SESSION_NAME
  exit 0
fi

tmux new-session -s $SESSION_NAME -n roscore -d

# Terminal 1
tmux send-keys -t $SESSION_NAME "roscore" C-m
sleep 5

# Terminal 2
tmux new-window -n detector -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:1 "export ROS_NAMESPACE=$ROS_NAMESPACE" C-m
tmux send-keys -t $SESSION_NAME:1 "roslaunch icg_apriltag_marker_detector icg_apriltag_marker_detector_tello.launch --wait" C-m

# Terminal 3
tmux new-window -n echo_markers -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:2 "rostopic echo /tello/apriltag_detector/detected_markers" C-m

# Terminal 4
tmux new-window -n task_scheduler -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:3 "rostopic pub /tello/task_scheduler/out std_msgs/Int32 \"data: 604\"" C-m

# Terminal 5
tmux new-window -n rosbag -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:4 "rosbag play $BAGFILE; rostopic pub /evaluate_pose_accuracy std_msgs/Empty \"{}\"" C-m

tmux attach-session -t $SESSION_NAME
