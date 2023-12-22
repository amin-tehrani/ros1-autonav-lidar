#include "ros/ros.h"
#include <ir2324_group_26/DetectAction.h>
#include "geometry_msgs/Point.h"
#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


typedef actionlib::SimpleActionServer<ir2324_group_26::DetectAction> Server;

// void moveTiago()

// detect()

class Controller {
  private:
    ros::NodeHandle nh;
    Server server;

    
  public:
    Controller(): server(nh, "controller", boost::bind(&Controller::execute, this, _1), false) {
      server.start();
    }
    
    
    void reachPointB(const geometry_msgs::Point &pointB) {
      actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> moveClient("move_base", true);

      moveClient.waitForServer();

      move_base_msgs::MoveBaseGoal moveGoal;

      moveGoal.target_pose.header.frame_id = "map";
      moveGoal.target_pose.pose.position = pointB;

      moveClient.sendGoal(moveGoal);

      bool timedout = !moveClient.waitForResult(ros::Duration(5));

      if (timedout) throw std::runtime_error("Timeout: reaching PointB timedout!");

      actionlib::SimpleClientGoalState state = moveClient.getState();

      if (state != actionlib::SimpleClientGoalState::SUCCEEDED) {
        throw std::runtime_error(state.toString().c_str());
      }
    }

    void detectObstacles(std::vector<geometry_msgs::Point> &obstacles) {
      // Detecting obstacles...
    }

    void execute(const ir2324_group_26::DetectGoalConstPtr &goal) {
      ir2324_group_26::DetectFeedback feedback;
      ir2324_group_26::DetectResult result;
      
      try {
        reachPointB(goal->pointB);
        detectObstacles(result.obstacles);
        server.setSucceeded(result);
      } catch (const std::exception& e) {
        ROS_ERROR("Reaching PointB error: %s", e.what());
        server.setAborted(result, e.what());
        return;
      }
      
    }

};



int main(int argc, char **argv) {
  ros::init(argc, argv, "controller");
  
  Controller controller;
  ros::spin();
  return 0;
}