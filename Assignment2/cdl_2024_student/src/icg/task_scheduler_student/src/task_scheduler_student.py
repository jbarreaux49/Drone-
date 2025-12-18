#!/usr/bin/env python
#
# ** task_scheduler_student.py **
# This task scheduler allows to take over the control from the task_scheduler, 
# and re-define the task programatically.
#
# Authors: Jun Zhang <jun.zhang@tugraz.at> 
#          Jesus Pestana Puerta <jesus.pestana@pro2future.at>
# Date: October 2024

from copy import deepcopy
import sys, os, getopt, json
import rospy, std_msgs.msg, geometry_msgs.msg
from icg_srvs.srv import SetPlannerWaypointParameter,SetWaypointParameter, SetAprilTagParameter, SetTrajectory4DParameter
import state_list as sl
import rospkg
from mav_planning_msgs.msg import PolynomialTrajectory4D
from mav_planning_msgs.msg import Point3D
from visualization_msgs.msg import Marker
from icg_msgs.msg import AprilTagDetection, AprilTagDetections
from std_msgs.msg import Header
from geometry_msgs.msg import Point

from icg_srvs.srv import SetPlannerWaypointParameter, SetPlannerWaypointParameterRequest
import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Int32



GOAL_MARKER_ID = 18
ENABLE_TURN_TO_MARKER = True
DRONE_TF_FRAME = "state_ref"

def usage():
  print(
    """
    ** task_scheduler_student.py **
    This task scheduler allows to take over the control from the task_scheduler, 
      and re-define the task programatically.

    Parameters: TBD (To Be Defined)

    Usage example:
      TBD 
    """
    )

# ** helper function **
def strToBool(x):
    return x in ("True","true",True)
# -- helper function --

cb_period_sec = 0.10

class TaskSchedulerStudent:

  def __init__(self):
    # ** Subscribers **
    self.sub_ts_input = rospy.Subscriber( # ts: task scheduler
      name="task_scheduler/in", data_class=std_msgs.msg.Int32, \
      callback=self.sub_ts_input_cb, buff_size=10)
    self.sub_ts_output = rospy.Subscriber( # ts: task scheduler
      name="task_scheduler/out", data_class=std_msgs.msg.Int32, \
      callback=self.sub_ts_output_cb, buff_size=10)

    self.sub_detected_markers = rospy.Subscriber(
      name="apriltag_detector/detected_markers", data_class=AprilTagDetections, \
      callback=self.sub_detected_markers_cb, buff_size=10)


    # ** Publishers **
    self.pub_ts_output = rospy.Publisher("task_scheduler/out", std_msgs.msg.Int32, queue_size=10)
    self.pub_ts_self_input = rospy.Publisher("task_scheduler/in", std_msgs.msg.Int32, queue_size=10)

    self.pub_planner_current_pos = rospy.Publisher("path_planner/current_position", Point, queue_size=10)
    self.pub_planner_goal_pos = rospy.Publisher("path_planner/goal_position", Point, queue_size=10)


    # [STUDENT TODO] You may need to add some state or command indicators
    # Variables related to timers
    self.ts_start_received = False
    self.tf_buffer = tf2_ros.Buffer()
    self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

    # Variables
    self.current_position = Point(1.5, -1.5, 1.1)
    self.planner_waypoint_reached = False

    # Currently detected marker
    self.current_marker_id = None
    self.current_waypoint = None
    self.current_waypoint_yaw = 0

    # States
    self.state_is_searching_marker = False
    self.state_reached_waypoint = True
    self.state_is_executing_trajectory = False
    self.state_is_turning_to_marker = False
    self.state_goal_reached = False
    self.state_turned_to_marker = True


  # [STUDENT TODO] You may need to add some state or command indicators
  def sub_ts_input_cb(self, msg):
    #rospy.loginfo("[task_scheduler_student][sub_ts_input_cb] Received: {}".format(str(sl.States(msg.data).name)) )
    if msg.data == sl.States.PLANNER_TRAJECTORY_PLANNED.value:
      rospy.loginfo("[task_scheduler_student][sub_ts_input_cb] Received: {}".format(str(sl.States(msg.data).name)) )
      self.planner_waypoint_reached = True

    if msg.data == sl.States.NAVI_TRAJECTORY_FINISHED.value:
      rospy.loginfo("[task_scheduler_student][sub_ts_output_cb] Received: {}".format(str(sl.States(msg.data).name)) )
      self.state_is_executing_trajectory = False
      self.state_reached_waypoint = True

      rospy.loginfo("[task_scheduler_student] Reached Waypoint start turning")
      if not self.state_is_turning_to_marker and ENABLE_TURN_TO_MARKER:
        self.turn_to_marker()    

      # reached goal
      if self.current_marker_id == GOAL_MARKER_ID:
        self.state_goal_reached = True
        self.pub_ts_output.publish(Int32(sl.States.TASK_SCHEDULER_2_STOPPED.value))
      else:
        self.current_waypoint = None

    if msg.data == sl.States.NAVI_WAYPOINT_REACHED.value:
      rospy.loginfo("[task_scheduler_student][sub_ts_output_cb] Received: {}".format(str(sl.States(msg.data).name)) )
      self.state_is_turning_to_marker = False
      self.state_turned_to_marker = True

  def sub_ts_output_cb(self, msg):
    #rospy.loginfo("[task_scheduler_student][sub_ts_output_cb] Received: {}".format(str(sl.States(msg.data).name)) )
    if msg.data == sl.States.TASK_SCHEDULER_2_START.value:
      rospy.loginfo("[task_scheduler_student][sub_ts_output_cb] Received: {}".format(str(sl.States(msg.data).name)) )
      self.ts_start_received = True
    
    

  def sub_detected_markers_cb(self, msg):
    detected_ids = [d.id for d in msg.detections]
    
    if self.state_is_searching_marker and len(detected_ids) > 0:
      self.current_marker_id = detected_ids[0]
      self.state_is_searching_marker = False
      rospy.loginfo(f"[task_scheduler_student] Detected marker ID: {self.current_marker_id}")
      self.get_marker_position(self.current_marker_id)
    


  def wait_connections(self):
    while self.pub_ts_output.get_num_connections() == 0 and not rospy.is_shutdown():
      rospy.loginfo("Waiting for subscriber to connect")
      rospy.sleep(0.5)

  def update_current_position_from_tf(self):
      try:
          transform = self.tf_buffer.lookup_transform("world", DRONE_TF_FRAME, rospy.Time())
          self.current_position.x = transform.transform.translation.x
          self.current_position.y = transform.transform.translation.y
          self.current_position.z = transform.transform.translation.z
          #rospy.loginfo(f"[task_scheduler_student] Updated current position: {self.current_position}")
      except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
          rospy.logwarn(f"[task_scheduler_student] Failed to get position from /tf: {e}")

  def search_for_current_maker(self):
    # Search marker
    rospy.loginfo(f"[task_scheduler_student] Searching for marker...")
    self.state_is_searching_marker = True
    self.pub_ts_output.publish(Int32(sl.States.APRILTAG_SEARCH_MARKERS.value))

  def stop_searching_marker(self):
    # Stop searching marker
    self.state_is_searching_marker = False
    self.pub_ts_output.publish(Int32(sl.States.APRILTAG_SET_IDLE.value))

  def get_marker_position(self, marker_id):
    try:
        apriltag_parser_service = rospy.ServiceProxy('apriltag_parser_service_server/parse_apriltag_info', SetAprilTagParameter)
        response = apriltag_parser_service(id=marker_id)

        if not response.success:
            rospy.logerr(f"[task_scheduler_student] Service failed for ID {marker_id}: {response.message}")
            return

        self.current_waypoint = response.goal_position
        self.current_waypoint_yaw = response.yaw
        self.state_reached_waypoint = False
        rospy.loginfo(f"[task_scheduler_student] Retrieved waypoint {marker_id}: x={self.current_waypoint.x}, y={self.current_waypoint.y}, z={self.current_waypoint.z}, yaw={self.current_waypoint_yaw}")

    except Exception as e:
        rospy.logerr(f"[task_scheduler_student] Error retrieving waypoint for ID {marker_id}: {e}")
        return

  def plan_trajectory(self):
    self.update_current_position_from_tf()
    rospy.loginfo(f"[task_scheduler_student] Planning trajectory to waypoint: {self.current_marker_id}")
    rospy.loginfo(f"[task_scheduler_student] Current position: {self.current_position}")

    #self.pub_planner_current_pos.publish(self.current_position)

    rospy.wait_for_service('path_planner/load_waypoint')
    try:
      planner_set_waypoint = rospy.ServiceProxy('path_planner/load_waypoint', SetPlannerWaypointParameter)
      header = Header(stamp=rospy.Time.now(), frame_id="world")  
      resp = planner_set_waypoint(header=header, goal_position=self.current_waypoint)
      print(resp)
    except rospy.ServiceException as e:
        rospy.logerr(f"[task_scheduler_student] Service call failed: {e}")
        return


    self.state_is_executing_trajectory = True
    self.state_turned_to_marker = False


  def turn_to_marker(self):
    rospy.loginfo(f"[task_scheduler_student] Turn to marker: {self.current_marker_id}")
    rospy.wait_for_service('navigation_controller/load_waypoint')

    # try:
    #   header = Header(stamp=rospy.Time.now(), frame_id="world")  
    #   navi_set_waypoint = rospy.ServiceProxy('navigation_controller/load_waypoint', SetWaypointParameter)
    #   resp = navi_set_waypoint(header=header, positon=self.current_waypoint, yaw=self.current_waypoint_yaw, absolute_cords=True)
    #   rospy.loginfo(f"[task_scheduler_student] Turn to marker response: {resp}")
    # except rospy.ServiceException as e:
    #     rospy.logerr(f"[task_scheduler_student] Service call failed: {e}")
    #     return
    

    try:
        navi_position = self.current_waypoint
        yaw = self.current_waypoint_yaw
        absolute_coords = True
        t_now = rospy.Time.now()
        frame_id = "world" if absolute_coords is True else "body"
        header = std_msgs.msg.Header( stamp=t_now, frame_id=frame_id)
        navi_set_waypoint = rospy.ServiceProxy('navigation_controller/load_waypoint', SetWaypointParameter)
        loginfo_msg = "[navi_set_waypoint][position=[{0}, {1}, {2}][yaw={3}][absolute_coords={4}]".format(navi_position.x,navi_position.y,navi_position.z,yaw,absolute_coords) 
        rospy.loginfo(loginfo_msg)
        resp_nc = navi_set_waypoint(header=header, position=navi_position, yaw=yaw, absolute_coords=absolute_coords)
        rospy.loginfo("{0}.response[success:{1}][message:'{2}']".format(loginfo_msg,resp_nc.success,resp_nc.message))
        if resp_nc.success:
          rospy.loginfo(loginfo_msg + " NAVI CONTROLLER rosservice call was successful!")
        else:
          rospy.loginfo(loginfo_msg + " NAVI CONTRPLANNER_TRAJECTORY_PLANNEDOLLER rosservice call failed!")
    except rospy.ServiceException as e:
        print("NC Service call failed: %s"%e)

    self.pub_ts_output.publish(Int32(sl.States.NAVI_POINT_TO_POINT_NAVIGATION.value))
    self.state_is_turning_to_marker = True

    pass


  def print_current_state(self):
    rospy.loginfo(f"[task_scheduler_student] Current state")
    rospy.loginfo(f"Searching for marker: {self.state_is_searching_marker}")
    rospy.loginfo(f"Reached waypoint:     {self.state_reached_waypoint}")
    rospy.loginfo(f"Executing trajectory: {self.state_is_executing_trajectory}")

  def start(self):
      rospy.loginfo("[task_scheduler_student] Starting the custom task scheduler...")

      # [1] Wait for start
      rospy.loginfo("[task_scheduler_student] Waiting for TASK_SCHEDULER_2_START signal...")
      while not self.ts_start_received and not rospy.is_shutdown():
          rospy.sleep(0.1)
      rospy.loginfo("[task_scheduler_student] TASK_SCHEDULER_2_START signal received.")
      self.pub_ts_self_input.publish(Int32(sl.States.TASK_SCHEDULER_2_STARTED.value))



      while not rospy.is_shutdown() and not self.state_goal_reached:
          #self.update_current_position_from_tf()
          # [2] Search for marker if not already searching and not executing trajectory but has reached waypoint
          if not self.state_is_searching_marker and self.state_reached_waypoint and not self.state_is_executing_trajectory and not self.state_is_turning_to_marker and self.state_turned_to_marker:
              self.search_for_current_maker()

          # Plan trajectory if marker is detected
          if not self.state_is_searching_marker and not self.state_reached_waypoint and not self.state_is_executing_trajectory and self.current_waypoint is not None:
              self.plan_trajectory()

          # reached waypoint
          #if not self.state_reached_waypoint and not self.state_is_executing_trajectory and not self.state_turned_to_marker:
             
               

          rospy.sleep(1)


      rospy.loginfo("[task_scheduler_student] Task completed. Stopping task scheduler...")
      self.pub_ts_self_input.publish(Int32(sl.States.TASK_SCHEDULER_2_STOPPED.value))
      return

      




def main():

  print("** BEGIN [0] Input parameters **")
  # print("Input parameter values:")
  print("-- END   [0] Input parameters --")
  print("")

  # ** 'global' variables **
  l_failed_assertions = list()
  debug = False
  # -- 'global' variables --

  print("** BEGIN [1] Loading data **")
  print("-- END   [1] Loading data --")

  print("** BEGIN [2] Create ROSNode object **")
  task_scheduler_sm = TaskSchedulerStudent()
  task_scheduler_sm.wait_connections()
  print("-- END   [2] Create ROSNode object --")

  print("** BEGIN [3] rospy.spin() **")
  task_scheduler_sm.start()
  rospy.spin()
  print("-- END   [3] rospy.spin() --")

  l_failed_assertions = list()
  return l_failed_assertions

if __name__ == '__main__':
  print("** BEGIN: task_scheduler_student.py script **")
  rospy.init_node('task_scheduler_student', disable_signals=True)
  l_failed_assertions = main()
  if len(l_failed_assertions)>0:
    print('Script failed, error/assertion numbers: "{0}".'.format(l_failed_assertions))
    print("--   END: task_scheduler_student.py script --")
    sys.exit( l_failed_assertions[0] )
  print("--   END: task_scheduler_student.py script --")
