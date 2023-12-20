#include "ros/ros.h"
#include "geometry_msgs/Point32.h"
#include <actionlib/client/simple_action_client.h>
#include <ir2324_group_26/MoveAction.h>


#define CLIENT_RESULT_TIMEOUT_SEC 5.0


int main(int argc, char **argv){
    ros::init(argc, argv, "move_tiago");
    ros::NodeHandle nh;

    if (argc != 3){
        ROS_INFO("Invalid input: pointB cordinates are not declared.");
        ROS_INFO("USAGE: move_tiago pointB_X pointB_Y");
        return 1;
    }

    geometry_msgs::Point32 pointB;

    pointB.x = atof(argv[1]);
    pointB.y = atof(argv[2]);
    pointB.z = 0;

    ROS_INFO("Target PoseB is set: (%f, %f)", pointB.x, pointB.y);

    actionlib::SimpleActionClient<ir2324_group_26::MoveAction> client("controller", true);

    ROS_INFO("Waiting the controller server...");
    
    client.waitForServer();
    
    ROS_INFO("Controller started");

    ir2324_group_26::MoveGoal goal;
    goal.pointB = pointB;

    client.sendGoal(goal);

    client.waitForResult(ros::Duration(CLIENT_RESULT_TIMEOUT_SEC));

    if (client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
        ROS_INFO("PoseB at (%f, %f) achieved.", pointB.x, pointB.y);
    } else {
        ROS_INFO("MoveAction fialed");
    }

    return 0;
}