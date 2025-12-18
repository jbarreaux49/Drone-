/*
 * icg_apriltag_marker_detector_ros.cpp
 *
 * Created on: Mai 16, 2019
 * Author: Michael Maurer
 * Modified: Jesus Pestana Puerta (November 2019)
 * Modified: Jun Zhang (October 2024)
 *
 */

#include <icg_apriltag_marker_fake/icg_apriltag_marker_fake_ros.h>
#include <mav_msgs/eigen_mav_msgs.h>
#include <iterator>
#include <Eigen/Core>
#include <std_msgs/Empty.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>


#include <opencv2/core/version.hpp>
#if (CV_VERSION_EPOCH == 2)
    #include <opencv2/highgui/highgui.hpp>
    #include <opencv2/opencv.hpp>
    #include <opencv2/core/core.hpp>
    #include <opencv2/core/eigen.hpp>
    #include <opencv2/core/version.hpp>
#elif (CV_VERSION_MAJOR == 3)
    #include <opencv2/core.hpp>
    #include <opencv2/imgproc.hpp>
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core/eigen.hpp>
#elif (CV_VERSION_MAJOR == 4)
    #include <opencv2/core.hpp>
    #include <opencv2/imgproc.hpp>
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core/eigen.hpp>
#endif

void printMarkerDetection(const TagDetection &tag, int detection_number = 0, std::string extra_info_str=std::string("")) {
        ROS_INFO_STREAM("Detection[" << detection_number << "] - " << extra_info_str);
        ROS_INFO_STREAM("  good: " << tag.good );
        ROS_INFO_STREAM("  obsCode: " << tag.obsCode );
        ROS_INFO_STREAM("  code: " << tag.code );
        ROS_INFO_STREAM("  id: " << tag.id );
        ROS_INFO_STREAM("  hammingDistance: " << tag.hammingDistance );
        ROS_INFO_STREAM("  observedPerimeter: " << tag.observedPerimeter << " [px]" );
        ROS_INFO_STREAM("  rotation: " << tag.rotation );
        ROS_INFO_STREAM("  p[0]: [" << tag.p[0].x << ", " << tag.p[0].y << "]" );
        ROS_INFO_STREAM("  p[1]: [" << tag.p[1].x << ", " << tag.p[1].y << "]" );
        ROS_INFO_STREAM("  p[2]: [" << tag.p[2].x << ", " << tag.p[2].y << "]" );
        ROS_INFO_STREAM("  p[3]: [" << tag.p[3].x << ", " << tag.p[3].y << "]" );
        ROS_INFO_STREAM("  cxy: [" << tag.cxy.x << ", " << tag.cxy.y << "]" );
}

IcgApriltagMarkerDetectorRos::IcgApriltagMarkerDetectorRos(ros::NodeHandle n, ros::NodeHandle pn):
    debug_im(false),
    detecting_markers(false),
    it_(pn),
    pnode_(pn),
    node_(n),
    image_counter_(0),
    marker_counter_(0)
{
    ROS_INFO("FAKE");
    apriltag_detector_ = NULL;
    sub_in_ = pnode_.subscribe( "in", 50, &IcgApriltagMarkerDetectorRos::onIn, this);
    pub_out_ = pnode_.advertise<std_msgs::Int32>("out",10);
    ROS_INFO("TSI: ICG_APRILTAG_MARKER_DETECTOR_IDLE ________ test");
    pub_out_.publish( CdlMsgsCommon::createMsg( CdlMsgsCommon::APRILTAG_IDLE ) );
    // pub_camera_pose_ = pnode_.advertise<geometry_msgs::PoseStamped>("camera_pose", 1);
    pub_detected_markers_ = pnode_.advertise<icg_msgs::AprilTagDetections>("detected_markers", 10);

    pnode_.param( std::string("config_file"), config_file, std::string("config_default.yaml") ); 
    this_package_path = ros::package::getPath("icg_apriltag_marker_fake");
	std::string config_file_path = this_package_path + "/config/" + config_file;
	ROS_INFO_STREAM("config_file_path: " << config_file_path);
    initWithFile(config_file_path);

    mocapPoseSub_ = node_.subscribe<geometry_msgs::PoseStamped>(
        "/mocap_node/tello/pose", 10,
        [this](const geometry_msgs::PoseStamped::ConstPtr& msg) {
            PoseInformation mocap_pose;
            mocap_pose.timestamp = msg->header.stamp;
            mocap_pose.position = Eigen::Vector3d(
                msg->pose.position.x,
                msg->pose.position.y,
                msg->pose.position.z);
            mocap_pose.orientation = Eigen::Quaterniond(
                msg->pose.orientation.w,
                msg->pose.orientation.x,
                msg->pose.orientation.y,
                msg->pose.orientation.z);

            mocapPoses.push_back(mocap_pose); 
        });

    ROS_INFO("Mocap subscriber initialized.");
    evaluation_command_sub_ = node_.subscribe<std_msgs::Empty>(
        "/evaluate_pose_accuracy", 1,
        [this](const std_msgs::Empty::ConstPtr&) {
            this->PoseComputeAccuracy();
        });

}


IcgApriltagMarkerDetectorRos::~IcgApriltagMarkerDetectorRos()
{
    // delete apriltag_detector_ object
    if (apriltag_detector_ != NULL)
    {
        delete apriltag_detector_;
        apriltag_detector_ = NULL;
    }
}

bool IcgApriltagMarkerDetectorRos::initWithFile(std::string config_file_ ) {
    YAML::Node node_root = YAML::LoadFile(config_file_);
    
    // Apriltag detector init
    YAML::Node tag_family_node = node_root["tag_family"];
    std::string tag_family = tag_family_node.as<std::string>();
    apriltag_family_.init(tag_family.c_str());
	// ** Original Setting **
	apriltag_params_.newQuadAlgorithm = 1;
    apriltag_params_.refineQuads = false;
    apriltag_params_.refineBad = false;
    // -- Original Setting --
	// ** Test Setting 01 **
    // apriltag_params_.newQuadAlgorithm = true;
    // apriltag_params_.refineQuads = true;
    // apriltag_params_.refineBad = true;
    // -- Test Setting 01 --
	// ** Test Setting 02 **
    // apriltag_params_.newQuadAlgorithm = false;
    // apriltag_params_.refineQuads = false;
    // apriltag_params_.refineBad = false;
    // -- Test Setting 02 --
    apriltag_detector_ = new TagDetector(apriltag_family_, apriltag_params_);

    YAML::Node node = node_root["possible_markers"];
    for (YAML::const_iterator it = node.begin(); it != node.end(); ++it) {
        // uint64_t tag_id = it->first.as<uint64_t>();
        int tag_id = it->first.as<int>();
        double   tag_size = it->second.as<double>();

        //ROS_INFO_STREAM("tag_id: " << tag_id << ", tag_size: " << tag_size);
        possible_markers_[tag_id] = tag_size;
    }

    ROS_INFO("Configuration loaded from file...");
    ROS_INFO_STREAM("tag_family: " << tag_family);
    for (std::map<int,float>::const_iterator it = possible_markers_.begin(); it != possible_markers_.end(); ++it) {
        ROS_INFO_STREAM("possible_markers_[" << it->first << "] => " << it->second);
    }

    return true;
}


void IcgApriltagMarkerDetectorRos::startDetectingMarkers()
{
    if (detecting_markers) {
        ROS_WARN("Marker detection is already running!");
        return;
    }

    detecting_markers = true;

    ROS_INFO("Starting fake AprilTag marker generator...");

    //ros::Publisher fake_marker_pub = node_.advertise<icg_msgs::AprilTagDetections>("detected_markers", 10);

    std::vector<int> marker_ids = {14, 16, 18}; // Liste des IDs à envoyer

    // publish the id of current marker
    icg_msgs::AprilTagDetections fake_detections;
    icg_msgs::AprilTagDetection fake_marker;
    fake_marker.id = marker_ids[marker_counter_]; 
    fake_detections.detections.clear(); 
    fake_detections.detections.push_back(fake_marker);

    ros::Duration(2.0).sleep(); 

    // publish the fake marker 10 times
    for (int i=0; i<10; i++) {
        ROS_INFO("Publishing fake marker...");
        pub_detected_markers_.publish(fake_detections);
        ros::Duration(1).sleep();
    }

    ros::Duration(5.0).sleep(); 

    // increment marker counter
    marker_counter_ = (marker_counter_ + 1) % marker_ids.size();

    ROS_INFO("Finished publishing fake marker.");
    detecting_markers = false; 
}



void IcgApriltagMarkerDetectorRos::stopDetectingMarkers()
{
    if (detecting_markers) {
        image_sub_.shutdown();
        camera_pub.shutdown();
    }
    ROS_INFO("Stopped detecting Apriltag markers!");
    pub_out_.publish( CdlMsgsCommon::createMsg( CdlMsgsCommon::APRILTAG_IDLE ) );
    detecting_markers = false;
}


void IcgApriltagMarkerDetectorRos::onNewImage(const sensor_msgs::Image::ConstPtr& p_img, const sensor_msgs::CameraInfo::ConstPtr& p_info)
{
    bool debug_output = false;

    // get image
    cv_bridge::CvImagePtr cv_ptr;

    try
    {
        cv_ptr = cv_bridge::toCvCopy( *p_img, sensor_msgs::image_encodings::MONO8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    //image_ = cv_ptr->image;
    //cv::Mat im;
    //cv::resize(cv_ptr->image,im,cv::Size(),2.0,2.0,cv::INTER_CUBIC);
    
    // detect marker
    cv::Point2d opticalCenter, focalLength;
    opticalCenter.x = p_info->K[2];
    opticalCenter.y = p_info->K[5];
    focalLength.x = p_info->K[0];
    focalLength.y = p_info->K[4];

    TagDetectionArray detections;
    apriltag_detector_->process( cv_ptr->image, opticalCenter, detections);
    if (debug_output) {
        ROS_INFO_STREAM("Got " << detections.size() << " detections");
    }

    // Selects currently only one possible marker out of detections
    // TODO: robust version with all possible detected markers
    TagDetection detection;
    bool foundMarker = false;
    bool print_possible_markers = false;
    bool print_impossible_markers = false;
    bool print_impossible_markers_02 = true;
    bool print_hamming_distance_hist = false;
    int num_possible_markers = 0;
    int num_impossible_markers = 0;
    static std::vector<ulong> hamming_distance_hist(6, 0);
    for (size_t i=0; i<detections.size(); ++i)
    {
        if (print_hamming_distance_hist) {
            uint hd = detections[i].hammingDistance;
            /*
            if (hamming_distance_hist.find(hd) != hamming_distance_hist.end()) {
                hamming_distance_hist[hd] = 0;
            }
            */
            hamming_distance_hist[hd]++;
        }

        if (possible_markers_.find(detections[i].id) != possible_markers_.end())
        {
            if (print_possible_markers) {
                printMarkerDetection( detections[i], i, "possible marker" );
            }
            if (!foundMarker) {
                detection = detections[i];
            }
            foundMarker = true;
            num_possible_markers++;
        } else {
            if (print_impossible_markers) {
                printMarkerDetection( detections[i], i, "IMPOSSIBLE marker" );
            }
            if (print_impossible_markers_02) {
                ROS_INFO_STREAM("Found IMPOSSIBLE marker with id:" << detections[i].id);
            }
            num_impossible_markers++;
        }
        
    } 
    if ( print_possible_markers && num_possible_markers>0 &&
         print_impossible_markers && num_impossible_markers>0 ) {
        ROS_INFO(" ");
    }
    if (print_hamming_distance_hist) {
        ROS_INFO("hamming_distance_hist");
        for (int hd=0; hd<6; hd++) {
            ROS_INFO_STREAM("  hd: " << hd << ", num_instances: " << hamming_distance_hist[hd] );
        }
    }

    if (!foundMarker)
        return;

    cv_bridge::CvImage *p_img_rgb;
    if (debug_im) {
        p_img_rgb = new cv_bridge::CvImage( p_img->header, std::string("mono8"), cv_ptr->image );
    }

    bool publish_poses = true;
    icg_msgs::AprilTagDetectionsPtr p_all_tags_msg( new icg_msgs::AprilTagDetections );
    p_all_tags_msg->detections.reserve(detections.size());
    p_all_tags_msg->header.stamp = p_img->header.stamp;
    p_all_tags_msg->header.frame_id = p_img->header.frame_id;
    for (size_t i=0; i<detections.size(); ++i) {
        TagDetection &tag = detections[i];

        if (possible_markers_.find(tag.id) != possible_markers_.end())
        {
            // do nothing, continue execution of the for-loop
            generateFrontoParallelView(cv_ptr->image, tag, image_counter_++);
        } else {
            // this markers should not be considered, it is likely an outlier,
			//   but importantly we do not even know its size.
            continue;
        }

        p_all_tags_msg->detections.push_back( icg_msgs::AprilTagDetection() );
        icg_msgs::AprilTagDetection &tag_msg = p_all_tags_msg->detections.back();

        tag_msg.id = tag.id;
        tag_msg.tag_size = possible_markers_[tag.id];

        for (int j=0; j<4; j++)  {
            tag_msg.corners2d[j].x = tag.p[j].x;
            tag_msg.corners2d[j].y = tag.p[j].y;
            if (debug_im) {
                // p_img_rgb;
                cv::Point p1a(tag.p[j].x-5, tag.p[j].y);
                cv::Point p1b(tag.p[j].x+5, tag.p[j].y);
                cv::line( p_img_rgb->image, p1a, p1b, cv::Scalar(255)); //crosshair horizontal
                cv::Point p2a(tag.p[j].x,   tag.p[j].y-5);
                cv::Point p2b(tag.p[j].x,   tag.p[j].y+5);
                cv::line( p_img_rgb->image, p2a, p2b, cv::Scalar(255)); //crosshair vertical
            }
        }
        tag_msg.cxy.x = tag.cxy.x;
        tag_msg.cxy.y = tag.cxy.y;

        tag_msg.hxy.x = tag.hxy.x;
        tag_msg.hxy.y = tag.hxy.y;

        // https://stackoverflow.com/a/20981227/896495
        if (tag.homography.isContinuous()) {
            // cv::Mat to std::vector
            //tag_msg.homography.assign(
            //    (float*)tag.homography.datastart, 
            //    (float*)tag.homography.dataend);
            // cv::Mat to boost::array
            std::copy(
                (float*)tag.homography.datastart, 
                (float*)tag.homography.dataend,
                tag_msg.homography.begin());
        } else {
            for (int j=0; j<9; j++) {
                tag_msg.homography[j] = tag.homography.at<float>(j);
            }
        }

        tag_msg.good = tag.good;
        tag_msg.obsCode = tag.obsCode;
        tag_msg.code = tag.code;
        tag_msg.hammingDistance = tag.hammingDistance;
        tag_msg.rotation = tag.rotation;
        tag_msg.observedPerimeter = tag.observedPerimeter;
        
        Eigen::Vector3d t_c_m( Eigen::Vector3d::Zero() );
        Eigen::Quaterniond q_c_m( Eigen::Quaterniond::Identity() );
        if (publish_poses) {
            cv::Mat rcv_c_m, tcv_c_m;
            CameraUtil::homographyToPoseCV(focalLength.x, focalLength.y, possible_markers_[tag.id],
                                        tag.homography,
                                        rcv_c_m, tcv_c_m);
            cv::cv2eigen(tcv_c_m,t_c_m);
            Eigen::Vector3d r_c_m;
            cv::cv2eigen(rcv_c_m, r_c_m);
            q_c_m = Eigen::Quaterniond( Eigen::AngleAxisd( r_c_m.norm(), r_c_m.normalized()) );

            PoseInformation current_pose;
            current_pose.timestamp = p_img->header.stamp; 
            current_pose.position = t_c_m;               
            current_pose.orientation = q_c_m;           

            estimatedPoses.push_back(current_pose);

            // Eigen::Vector3d t_w_m( 0.0, 0.0, 0.0);
            // Eigen::Matrix3d R_w_m = Eigen::MatrixXd::Identity(3,3);
            // R_w_m = marker_estimated_pose.setRotation(R_w_c * R_c_m);
            // t_w_m = marker_estimated_pose.setCameraCenter(t_w_c + R_w_c * t_c_m);

            if (debug_output) {
                ROS_INFO_STREAM("tag.id: " << tag.id);
                ROS_INFO_STREAM("  R_c_m: " << Eigen::Matrix3d(q_c_m) );
                ROS_INFO_STREAM("  t_c_m: " << t_c_m.transpose() );
            }

            if (false) { //Publish in "~/camera_pose topic"
                geometry_msgs::PoseStampedPtr p_camera_pose_( new geometry_msgs::PoseStamped );
                p_camera_pose_->header.stamp = p_img->header.stamp;
                p_camera_pose_->header.frame_id = p_img->header.frame_id;
                mav_msgs::pointEigenToMsg( t_c_m, &(p_camera_pose_->pose.position) );
                mav_msgs::quaternionEigenToMsg( q_c_m, &(p_camera_pose_->pose.orientation) );
                // pub_camera_pose_.publish(p_camera_pose_);
            }
        }
        mav_msgs::pointEigenToMsg( t_c_m, &(tag_msg.pose.position) );
        mav_msgs::quaternionEigenToMsg( q_c_m, &(tag_msg.pose.orientation) );

        // publish marker as tf
        geometry_msgs::TransformStamped tf_stmpd_;
        tf_stmpd_.header = p_all_tags_msg->header;     
        {       
            std::ostringstream ss;
            ss << "marker_" << tag_msg.id;
            tf_stmpd_.child_frame_id = ss.str();
        }
        tf_stmpd_.transform.rotation = tag_msg.pose.orientation;
        tf_stmpd_.transform.translation.x = tag_msg.pose.position.x;
        tf_stmpd_.transform.translation.y = tag_msg.pose.position.y;
        tf_stmpd_.transform.translation.z = tag_msg.pose.position.z;
        tfbc.sendTransform( tf_stmpd_ );
    }
    pub_detected_markers_.publish(p_all_tags_msg);
    if (debug_im) {
        sensor_msgs::ImagePtr img_rgb_msg = p_img_rgb->toImageMsg();
        camera_pub.publish( img_rgb_msg, p_info);
    }
}

void IcgApriltagMarkerDetectorRos::onIn(const std_msgs::Int32::ConstPtr& p_msg) 
{
    // filter task_scheduler commands to the range of this node
    if ( !( ( 600 <= p_msg->data ) && ( p_msg->data < 650 ) ) )
        return;
    switch (p_msg->data) {
    case CdlMsgsCommon::APRILTAG_SEARCH_MARKERS: {
        ROS_INFO("TSI: APRILTAG_SEARCH_MARKERS");
        startDetectingMarkers();
        } break;
    case CdlMsgsCommon::APRILTAG_SET_IDLE: {
        ROS_INFO("TSI: APRILTAG_SET_IDLE");
        stopDetectingMarkers();
        } break;    
        default: {
        ROS_INFO("TSI: Unknown task scheduler command.");
        } break;
    }
}

Eigen::Affine3d IcgApriltagMarkerDetectorRos::computeAlignment(const std::vector<Eigen::Vector3d>& est_positions, const std::vector<Eigen::Vector3d>& mocap_positions) {
    Eigen::Matrix3Xd P_est(3, est_positions.size());
    Eigen::Matrix3Xd P_mocap(3, mocap_positions.size());

    for (size_t i = 0; i < est_positions.size(); ++i) {
        P_est.col(i) = est_positions[i];
        P_mocap.col(i) = mocap_positions[i];
    }

    Eigen::Vector3d P_est_mean = P_est.rowwise().mean();
    Eigen::Vector3d P_mocap_mean = P_mocap.rowwise().mean();

    P_est.colwise() -= P_est_mean;
    P_mocap.colwise() -= P_mocap_mean;


    Eigen::Matrix3d H = P_est * P_mocap.transpose();

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R = svd.matrixV() * svd.matrixU().transpose();

    if (R.determinant() < 0) {
        Eigen::Matrix3d V = svd.matrixV();
        V.col(2) *= -1;
        R = V * svd.matrixU().transpose();
    }

    Eigen::Vector3d t = P_mocap_mean - R * P_est_mean;

    Eigen::Affine3d transform = Eigen::Affine3d::Identity();
    transform.linear() = R;
    transform.translation() = t;

    return transform;
}

void IcgApriltagMarkerDetectorRos::PoseComputeAccuracy() {
    double initial_timestamp = estimatedPoses.front().timestamp.toSec();

    std::vector<std::pair<PoseInformation, PoseInformation>> matchedPoses;
    for (const auto& est_pose : estimatedPoses) {
        auto closest_mocap = std::min_element(
            mocapPoses.begin(), mocapPoses.end(),
            [&est_pose](const PoseInformation& a, const PoseInformation& b) {
                return std::abs((a.timestamp - est_pose.timestamp).toSec()) < 
                       std::abs((b.timestamp - est_pose.timestamp).toSec());
            });
        if (closest_mocap != mocapPoses.end()) {
            matchedPoses.emplace_back(est_pose, *closest_mocap);
        }
    }


    std::vector<Eigen::Vector3d> est_positions, mocap_positions;
    for (const auto& [est, mocap] : matchedPoses) {
        est_positions.push_back(est.position);
        mocap_positions.push_back(mocap.position);
    }

    Eigen::Affine3d alignment_transform = computeAlignment(est_positions, mocap_positions);

    for (auto& [est, mocap] : matchedPoses) {
        est.position = alignment_transform *est.position;
    }

    double sum = 0.0;
    int count = 0;

    for (size_t i = 1; i < matchedPoses.size(); ++i) {
        const auto& [prev_est, prev_mocap] = matchedPoses[i - 1];
        const auto& [curr_est, curr_mocap] = matchedPoses[i];
        Eigen::Vector3d delta_est = curr_est.position - prev_est.position;
        Eigen::Vector3d delta_mocap = curr_mocap.position - prev_mocap.position;
        double rpe = (delta_est - delta_mocap).norm();
        sum += rpe;
        count++;
    }

    double rpeValue = (count > 0) ? sum / count : 0.0;
    ROS_INFO_STREAM("RPE: " << rpeValue);
}



// Fonction pour vérifier si un dossier existe
bool directoryExists(const std::string& path) {
    struct stat info;
    return (stat(path.c_str(), &info) == 0 && (info.st_mode & S_IFDIR));
}

// Fonction pour créer un dossier
void createDirectory(const std::string& path) {
    if (!directoryExists(path)) {
        mkdir(path.c_str(), 0777); // Permissions par défaut
    }
}

void IcgApriltagMarkerDetectorRos::generateFrontoParallelView(const cv::Mat &input_image, const TagDetection &tag, int image_index) {
    //Fisrtly he have to get the 4 corners from tag 
    std::vector<cv::Point2f> the4corners={cv::Point2f(tag.p[0].x,tag.p[0].y),cv::Point2f(tag.p[1].x,tag.p[1].y),cv::Point2f(tag.p[2].x,tag.p[2].y),cv::Point2f(tag.p[3].x,tag.p[3].y)};
    std::vector<cv::Point2f> result = {cv::Point2f(0,0),cv::Point2f(500,0),cv::Point2f(500,500),cv::Point2f(0,500)};
    //He have to compute the homography then 
    cv::Mat homographyComputed = cv::getPerspectiveTransform(the4corners,result);
    cv::Mat parallelres;
    cv::warpPerspective(input_image,parallelres,homographyComputed,cv::Size(500,500));
    std::string output_directory = "/home/student/Documents/camera-drones/Assignment3";
    std::ostringstream filename;
    filename << output_directory <<"/marker_"<<tag.id <<"_image_"<<image_index<<".jpg";
    cv::imwrite(filename.str(), parallelres);
    cv::imshow("The result:",parallelres);
    cv::waitKey(1);
}
