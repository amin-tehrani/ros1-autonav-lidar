#include "ros/ros.h"
#include <ir2324_group_26/DetectAction.h>
#include "geometry_msgs/Point.h"
#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


#define SERVER_NAME "controller"
#define MOVE_BASE_TIMEOUT 1000 // seconds

typedef actionlib::SimpleActionServer<ir2324_group_26::DetectAction> ActionServer;

// void moveTiago()

// detect()

class Controller {
  private:
    ros::NodeHandle nh;
    ActionServer server;

    void reachPointB(const geometry_msgs::Point &pointB) {
      actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> moveClient("move_base", true);

      moveClient.waitForServer();

      move_base_msgs::MoveBaseGoal moveGoal;

      moveGoal.target_pose.header.frame_id = "map";
      moveGoal.target_pose.pose.position = pointB;

      tf2::Quaternion orientation;
      orientation.setRPY(0,0,-1.0);
      moveGoal.target_pose.pose.orientation = tf2::toMsg(orientation);

      moveClient.sendGoal(moveGoal);
      
      publishFeedback("The robot is moving");

      bool timedout = !moveClient.waitForResult(ros::Duration(MOVE_BASE_TIMEOUT));

      if (timedout) throw std::runtime_error("Timeout: reaching PointB timedout!");

      actionlib::SimpleClientGoalState state = moveClient.getState();

      if (state != actionlib::SimpleClientGoalState::SUCCEEDED){
        throw std::runtime_error(state.getText().c_str());
      }
      
    }

    void detectObstacles(std::vector<geometry_msgs::Point> &obstacles) {
      // Detecting obstacles...
    }

    void publishFeedback(const std::string &state) {
      ir2324_group_26::DetectFeedback fb;
      fb.current_state = state;
      server.publishFeedback(fb);
      ROS_INFO("PubFeedback: %s", fb.current_state.c_str());
    }

  public:
    Controller(): server(nh,SERVER_NAME, boost::bind(&Controller::execute, this, _1), false) {};
    
    void start() {
      ROS_INFO("Starting controller action server...");
      server.start();
      ROS_INFO("Controller action server started. Waiting for requests...\n");
    }
    
  
    void execute(const ir2324_group_26::DetectGoalConstPtr &goal) {
      ROS_INFO("New request received, goal point: (%f, %f)", goal->pointB.x,goal->pointB.y);

      ir2324_group_26::DetectResult result;
      
      try {
        ROS_INFO("Start Reaching PointB...");
        publishFeedback("The robot started moving.");

        reachPointB(goal->pointB);

        ROS_INFO("PointB reached.");
        publishFeedback("The robot is stopped.");
      } catch (const std::exception& e) {
        ROS_ERROR("Reaching PointB error: %s", e.what());
        server.setAborted(result, e.what());
        return;
      }
      
      try {
        ROS_INFO("Start Detecting Obstacles...");
        publishFeedback("The robot started the detection of the obstacles.");

        detectObstacles(result.obstacles);

        ROS_INFO("Obstacles detected, number of obstacles: %ld", result.obstacles.size());
        publishFeedback("The detection is finished");
      } catch (const std::exception& e) {
        ROS_ERROR("Detecting obstacles error: %s", e.what());
        server.setAborted(result, e.what());
        return;
      }
 
      server.setSucceeded(result);
    }

};



int main(int argc, char **argv) {
  ros::init(argc, argv, SERVER_NAME);
  
  Controller controller;
  controller.start();
  ros::spin();
  return 0;
}