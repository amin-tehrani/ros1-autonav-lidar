
#include <ros/ros.h>
#include <nav_msgs/GetMap.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>

void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& mapMsg)
{
    int mapWidth = mapMsg->info.width;
    int mapHeight = mapMsg->info.height;
    const std::vector<int8_t>& mapData = mapMsg->data;

    ROS_INFO("Received map with dimensions: %d x %d", mapWidth, mapHeight);
    ROS_INFO("Size of map data is %u", mapData.size());
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "map_loader_node");
    ros::NodeHandle nh;

    if (argc < 4)
    {
        ROS_ERROR("Usage: %s <goal_x> <goal_y>", argv[0]);
        return 1;
    }

    // Create a publisher for the goal
    ros::Publisher goal_pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);

    ros::Rate loop_rate(1);  // Adjust the rate as needed

    while (ros::ok())
    {
        // Create a PoseStamped message for the goal
        geometry_msgs::PoseStamped goal_msg;
        goal_msg.header.frame_id = "map";
        goal_msg.pose.position.x = atof(argv[1]);
        goal_msg.pose.position.y = atof(argv[2]);

        double theta = atof(argv[3]);
        goal_msg.pose.orientation.w = cos(theta / 2.0);
        goal_msg.pose.orientation.z = sin(theta / 2.0);

        // Publish the goal
        ROS_INFO("Sending goal: x=%.2f, y=%.2f, theta=%.2f", goal_msg.pose.position.x, goal_msg.pose.position.y, theta);
        goal_pub.publish(goal_msg);

        ros::spinOnce();
        loop_rate.sleep();
        // break;
    }

    ros::Subscriber mapSubscriber = nh.subscribe("/map", 1, mapCallback);
    ros::spin();

    return 0;
}
