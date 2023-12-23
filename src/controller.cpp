#include "ros/ros.h"
#include <ir2324_group_26/DetectAction.h>
#include "geometry_msgs/Point.h"
#include <sensor_msgs/PointCloud.h>
#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


#define SERVER_NAME "controller"
#define MOVE_BASE_TIMEOUT 1000 // seconds
#define DETECTION_TIMEOUT 10   // seconds, int

typedef actionlib::SimpleActionServer<ir2324_group_26::DetectAction> ActionServer;


class Controller {
  private:
    ros::NodeHandle nh;
    ActionServer server;


    void reachPointB(const geometry_msgs::Point &pointB) {
      actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> moveClient("move_base", true);

      moveClient.waitForServer();

      move_base_msgs::MoveBaseGoal moveGoal;

      moveGoal.target_pose.header.frame_id = "map";
      moveGoal.target_pose.header.stamp = ros::Time::now();
      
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

    std::vector<geometry_msgs::Point> *_obstacles_ptr;

    void detectObstaclesCallback(const sensor_msgs::PointCloud::ConstPtr &obstacles_pCloud) {
      if (!_obstacles_ptr) return;
      if (!_obstacles_ptr->empty()) return;

      for (const auto &point32 : obstacles_pCloud->points) {
        geometry_msgs::Point p;
        p.x = point32.x;
        p.y = point32.y;
        p.z = 0;
        _obstacles_ptr->push_back(p);
      }
      ROS_INFO("recieved obs cloud: %ld", obstacles_pCloud->points.size());
    }

    void detectObstacles(std::vector<geometry_msgs::Point> &result_obstacles) {
      _obstacles_ptr = &result_obstacles;
      _obstacles_ptr->clear();
      ros::Subscriber obstaclesSub = this->nh.subscribe("/obstacles", 1, &Controller::detectObstaclesCallback, this);
      
      ros::Rate loop_rate(1);
      int cycles = 0;
      while (_obstacles_ptr->empty() && cycles < DETECTION_TIMEOUT) {
        // Waiting for obstacles_scanner to scan
        ++cycles;
        loop_rate.sleep();
      }
      obstaclesSub.shutdown();
      return;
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