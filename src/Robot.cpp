#include <ros/ros.h>
#include <nav_msgs/GetMap.h>

void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& mapMsg)
{

    int mapWidth = mapMsg->info.width;
    int mapHeight = mapMsg->info.height;
    const std::vector<int8_t>& mapData = mapMsg->data;

    ROS_INFO("Received map with dimensions: %d x %d", mapWidth, mapHeight);
    ROS_INFO("Size of map data is %u", mapData.size());
    // for (int i = 0; i < mapData.size(); i++){
    //     ROS_INFO("data %u is %d", i, static_cast<int>(mapData[i]));
    // }
}



int main(int argc, char** argv)
{
    ros::init(argc, argv, "map_loader_node");
    ros::NodeHandle nh;

    if (argc < 3)
    {
        ROS_ERROR("Usage: %s <goal_x> <goal_y>", argv[0]);
        return 1;
    }

    double goalX = std::stod(argv[1]);
    double goalY = std::stod(argv[2]);

    ROS_INFO("Goal coordinates: %f, %f", goalX, goalY);


    ros::Subscriber mapSubscriber = nh.subscribe("/map", 1, mapCallback);
    ros::spin();


    return 0;
}
