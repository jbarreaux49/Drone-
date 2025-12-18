#!/bin/bash

SESSION_NAME="task_scheduler_test"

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
tmux new-window -n fake_marker_generator -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:1 "roslaunch icg_apriltag_marker_fake icg_apriltag_marker_fake_tello.launch --wait" C-m
sleep 2

# Terminal 3
tmux new-window -n  dla2_path_planner -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:2 "rosrun dla2_path_planner dla2_path_planner_ros_node --runtime 5.0 --planner RRTStar -o WeightedLengthAndClearanceCombo --bt_file maze_synthetic.bt" C-m

# Terminal 4
tmux new-window -n trajectory_generator -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:3 "roslaunch mav_trajectory_generation_example dla3_trajectory_generator.launch" C-m

# Terminal 5
tmux new-window -n trajectory_sampler -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:4 "roslaunch mav_trajectory_generation_example dla3_trajectory_sampler.launch --wait" C-m

# Terminal 6
tmux new-window -n apriltag_parser -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:5 "rosrun dla2_path_planner dla2_path_planner_apriltag_parser_service_server" C-m

# Terminal 7
tmux new-window -n task_scheduler -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:6 "python3 /home/student/Documents/camera-drones/cdl_2024_student/src/icg/task_scheduler_student/src/task_scheduler_student.py" C-m

# Terminal 8
tmux new-window -n rviz -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:7 "rosrun rviz rviz -d $(rospack find cdl_common)/scripts/cdl_assignments/rviz/img_pp3.rviz" C-m

# Terminal 9
tmux new-window -n trajectory_visualization -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:8 "rosrun dla2_path_planner dla2_path_planner_trajectory_visualization" C-m

# Terminal 10
tmux new-window -n octomap -t $SESSION_NAME
tmux send-keys -t $SESSION_NAME:9 "roslaunch $(rospack find cdl_common)/launch/cdl_assignments/octomap_mapping_a2.launch octomap_file:=maze_synthetic_display.bt --wait" C-m



# Show terminal 1 and terminal 2 next to each other
tmux select-window -t $SESSION_NAME:6




tmux attach-session -t $SESSION_NAME
