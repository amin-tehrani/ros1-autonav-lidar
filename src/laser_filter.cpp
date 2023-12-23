#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>

#define DEFAULT_MIN_RANGE 0.2

class LaserFilterNode {
public:
    LaserFilterNode() : nh("~") {
        // Set up the LaserScan subscriber and publisher
        laser_sub = nh.subscribe("/scan", 1, &LaserFilterNode::laserCallback, this);
        filtered_laser_pub = nh.advertise<sensor_msgs::LaserScan>("/filtered_scan", 1);

        // Set the minimum laser range threshold using rosparam
        nh.param<double>("min_laser_range", min_laser_range, DEFAULT_MIN_RANGE);
    }

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& laser_msg) {
        // Filter the laser scan based on the minimum range threshold
        sensor_msgs::LaserScan filtered_laser_msg = *laser_msg;
        for (size_t i = 0; i < laser_msg->ranges.size(); ++i) {
            if (filtered_laser_msg.ranges[i] < min_laser_range) {
                filtered_laser_msg.ranges[i] = std::numeric_limits<float>::infinity();
            }
        }

        // Publish the filtered laser scan
        filtered_laser_pub.publish(filtered_laser_msg);
    }

private:
    ros::NodeHandle nh;
    ros::Subscriber laser_sub;
    ros::Publisher filtered_laser_pub;
    double min_laser_range;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "custom_laser_filter");
    LaserFilterNode laser_filter;

    ros::spin();

    return 0;
}
