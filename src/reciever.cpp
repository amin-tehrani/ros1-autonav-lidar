#include "ros/ros.h"
#include <geometry_msgs/PoseStamped.h>

void messageCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
//   ROS_INFO("I heard: [%d] [%d] [%d]", msg->A, msg->B, msg->C);
ROS_INFO("x: %f, y= %f", msg->pose.position.x, msg->pose.position.y);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "reciever");
  ros::NodeHandle n;
  ros::Subscriber sub = n.subscribe("/move_base_simple/goal", 1000, messageCallback);
  ros::spin();
  return 0;
}

