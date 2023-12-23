#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/sac_segmentation.h>

#define DEFAULT_MIN_RANGE 0.2

class LaserFilterNode {
public:
    LaserFilterNode() : nh("~") {
        // Set up the LaserScan subscriber and publisher
        laser_sub = nh.subscribe("/scan", 1, &LaserFilterNode::laserCallback, this);
        filtered_laser_pub = nh.advertise<sensor_msgs::LaserScan>("/filtered_scan", 1);

        // Set the minimum laser range threshold using rosparam
        nh.param<double>("min_laser_range", min_laser_range, DEFAULT_MIN_RANGE);
        nh.param<double>("pcl_dist_threshold", pcl_dist_threshold, 0.1);
        nh.param<double>("filter_dist_threshold", filter_dist_threshold, 0);
    }

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& laser_msg) {
        // Filter the laser scan based on the minimum range threshold
        sensor_msgs::LaserScan filtered_laser_msg = *laser_msg;
        for (size_t i = 0; i < laser_msg->ranges.size(); ++i) {
            if (filtered_laser_msg.ranges[i] < min_laser_range) {
                filtered_laser_msg.ranges[i] = std::numeric_limits<float>::infinity();
            }
        }

        // Convert laser scan to PCL PointCloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        convertLaserToPointCloud(laser_msg, cloud);

        // Apply PCL segmentation to detect lines
        detectAndRemoveLines(cloud);

        // Publish the filtered laser scan
        publishFilteredLaserScan(filtered_laser_msg, cloud);
    }

private:
    ros::NodeHandle nh;
    ros::Subscriber laser_sub;
    ros::Publisher filtered_laser_pub;
    double min_laser_range;
    double pcl_dist_threshold;
    double filter_dist_threshold;

    void convertLaserToPointCloud(const sensor_msgs::LaserScan::ConstPtr& laser_msg,
                                  pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        for (size_t i = 0; i < laser_msg->ranges.size(); ++i) {
            double range = laser_msg->ranges[i];
            double angle = laser_msg->angle_min + i * laser_msg->angle_increment;

            pcl::PointXYZ point;
            point.x = range * cos(angle);
            point.y = range * sin(angle);
            point.z = 0.0;  // Assuming 2D laser data

            cloud->push_back(point);
        }
    }

    void detectAndRemoveLines(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
    // Perform PCL segmentation to detect lines
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_LINE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(pcl_dist_threshold);  // Adjust the threshold as needed

    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    // Remove points lying on detected lines
    removePointsOnLines(cloud, inliers);
}

void removePointsOnLines(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                         const pcl::PointIndices::Ptr& inliers) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ExtractIndices<pcl::PointXYZ> extract;

    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(true);
    extract.filter(*filtered_cloud);

    // Replace the original cloud with the filtered one
    cloud->swap(*filtered_cloud);
}

void publishFilteredLaserScan(sensor_msgs::LaserScan& laser_msg,
                              const pcl::PointCloud<pcl::PointXYZ>::Ptr& filtered_cloud) {
    
    for (size_t i = 0; i < laser_msg.ranges.size(); ++i) {
        double range = laser_msg.ranges[i];
        double angle = laser_msg.angle_min + i * laser_msg.angle_increment;

        float x = range * cos(angle);
        float y = range * sin(angle);
        bool matched = false;
        for (const auto& cpoint : filtered_cloud->points) {
            if (abs(x - cpoint.x) <= filter_dist_threshold &&  abs(y - cpoint.y) <= filter_dist_threshold){
                matched = true;
                break;
            }
        }
        if (!matched) {
            laser_msg.ranges[i] = std::numeric_limits<float>::infinity();
        }
    }
    // Publish the filtered LaserScan message
    filtered_laser_pub.publish(laser_msg);
}
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "custom_laser_filter");
    LaserFilterNode laser_filter;

    ros::spin();

    return 0;
}
