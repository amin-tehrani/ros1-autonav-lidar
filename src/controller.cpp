#include "ros/ros.h"
#include <ir2324_group_26/MoveAction.h>
#include "geometry_msgs/Point32.h"
#include <actionlib/server/simple_action_server.h>

typedef actionlib::SimpleActionServer<ir2324_group_26::MoveAction> Server;

void execute(const ir2324_group_26::MoveGoalConstPtr &goal, Server *server) {
  ir2324_group_26::MoveFeedback feedback;
  ir2324_group_26::MoveResult result;  //Empty result

  server->setSucceeded(result);
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "controller");
  ros::NodeHandle nh;
  Server server(n, "controller", boost::bind(&execute, _1, &server), false);
  server.start();
  ros::spin();
  return 0;
}