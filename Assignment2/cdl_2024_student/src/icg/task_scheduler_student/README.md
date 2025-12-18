## task_scheduler_student:

This task scheduler allows to take over the control from the task_scheduler, and re-define the task programatically.


To run the assignment commands, use bash ./scripts/ass2_assignment4.sh.

I created the fake AprilTag, but for testing purposes, I just manually set the AprilTag IDs in task_scheduler_student.py for now because adding wait times was causing strange behavior before.

To solve the issue where the calculated path always starts from the same location, even after completing a previous trajectory, I tried modifying current_position so that the path_planner starts from the drone's updated current position. However, no data seemed to be available there, so I thought about using /path_planner/current_position instead, which seemed more aligned with the data used by the path planner to determine the starting point for trajectory calculation.

But this approach is causing errors in terminal 2.