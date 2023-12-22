#include "ros/ros.h"
#include <ir2324_group_26/DetectAction.h>
#include "geometry_msgs/Point32.h"
#include <actionlib/server/simple_action_server.h>

typedef actionlib::SimpleActionServer<ir2324_group_26::DetectAction> Server;

// void moveTiago()

// detect()

class Controller {
  private:
    ros::NodeHandle nh;
    Server server;

    
  public:
    Controller(): server(nh, "controller", boost::bind(&Controller::execute, this, _1), false) {}
    
    // ~Controller(void){}

    void execute(const ir2324_group_26::DetectGoalConstPtr &goal) {
      ir2324_group_26::DetectFeedback feedback;
      ir2324_group_26::DetectResult result;  //Empty result

      server.setSucceeded(result);
    }

};



int main(int argc, char **argv) {
  ros::init(argc, argv, "controller");
  
  Controller controller;
  ros::spin();
  return 0;
}