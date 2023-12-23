#include "ros/ros.h"
#include "geometry_msgs/Point.h"
#include <actionlib/client/simple_action_client.h>
#include <ir2324_group_26/DetectAction.h>


#define CLIENT_RESULT_TIMEOUT_SEC 1000

typedef actionlib::SimpleActionClient<ir2324_group_26::DetectAction> ActionClient;

void fbCallback(const ir2324_group_26::DetectFeedbackConstPtr& fb) {
    ROS_INFO("Feedback: %s", fb->current_state.c_str());
}

int main(int argc, char **argv){
    ros::init(argc, argv, "detect_obstacles");
    ros::NodeHandle nh;

    if (argc != 3){
        ROS_INFO("Invalid input: pointB cordinates are not declared.");
        ROS_INFO("USAGE: detect_obstacles pointB_X pointB_Y");
        return 1;
    }

    geometry_msgs::Point pointB;

    pointB.x = atof(argv[1]);
    pointB.y = atof(argv[2]);
    pointB.z = 0;

    ROS_INFO("Target PoseB is set: (%f, %f)", pointB.x, pointB.y);

    ActionClient client(nh,"controller", true);

    ROS_INFO("Setting up feedback subscriber...");
    // ros::Subscriber fbSub = nh.subscribe("controller/feedback", 10, fbCallback);

    ROS_INFO("Feedback subscriber set. Waiting the controller server...");
    client.waitForServer();
    
    ROS_INFO("Conntected to the controller.");

    ir2324_group_26::DetectGoal goal;
    goal.pointB = pointB;

    client.sendGoal(
        goal,
        ActionClient::SimpleDoneCallback(),
        ActionClient::SimpleActiveCallback(),
        fbCallback
    );

    ROS_INFO("Goal sent. Waiting for the result %d seconds...", (int)CLIENT_RESULT_TIMEOUT_SEC);

    bool timedout = !client.waitForResult(ros::Duration(CLIENT_RESULT_TIMEOUT_SEC));
    
    if (timedout) {
        ROS_ERROR("Detect action timedout");
        return 2;
    }

    if (client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
        auto result = client.getResult();
        std::stringstream obstacles_ss;
        for (const auto obsPoint : result->obstacles) {
            obstacles_ss << "(" << obsPoint.x << ", " << obsPoint.y << ")";
            obstacles_ss << ", "; // Separator
        }
        ROS_INFO("Detect action is done, obstacles: %s", obstacles_ss.str().c_str());
        return 0;
    } else {
        ROS_ERROR("Detect action fialed, reason: %s", client.getState().getText().c_str());
        return 3;
    }
}