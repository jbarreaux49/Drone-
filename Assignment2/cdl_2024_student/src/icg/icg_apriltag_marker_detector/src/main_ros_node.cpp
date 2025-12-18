/*
 *  IcgApriltagMarkerDetectorNode.cpp
 *
 *  Description: based on Swatbotics apriltag-cpp
 *               https://github.com/swatbotics/apriltags-cpp.git
 *
 *  [STUDENT TODO] Finish creating the apriltag marker detector node below with codes in 
 *                 the main() function and necessary head files. An example can be referred as:
 *                 https://industrial-training-master.readthedocs.io/en/melodic/_source/session1/Creating-a-ROS-Package-and-Node.html
 *                 
 */

#include "icg_apriltag_marker_detector/icg_apriltag_marker_detector_ros.h"  
#include <stdio.h>
#include <string.h>
#include <iostream>
#include <ros/ros.h>  


int main(int argc, char** argv)
{
    ROS_INFO("Checking input arguments!");
    ROS_INFO_STREAM("argc: " << argc);
    for (int i=0; i<argc; i++) {
        ROS_INFO_STREAM("argv[" << i << "]: " << argv[i]);
    }
    ROS_INFO("\n");
    ros::init(argc, argv, "apriltag_marker_detector_node");  
    ros::NodeHandle nh;  
    ros::NodeHandle pnh("~");  
    ROS_INFO("We are starting the node");
    IcgApriltagMarkerDetectorRos detector(nh, pnh);
    ROS_INFO("The node is started...");
    ros::spin();
    return 0;
}
