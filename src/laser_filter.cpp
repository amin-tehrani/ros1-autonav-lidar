#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

#define DEFAULT_MIN_RANGE 0.2
#define DEFAULT_TOLERANCE 0.1

class LaserFilterNode {
public:
    LaserFilterNode() : nh("~"), map_subtraction_tolerance(DEFAULT_TOLERANCE) {
        laser_sub = nh.subscribe("/scan", 1, &LaserFilterNode::laserCallback, this);
        map_sub = nh.subscribe("/nav_msg", 1, &LaserFilterNode::mapCallback, this);
        filtered_laser_pub = nh.advertise<sensor_msgs::LaserScan>("/filtered_scan", 1);

        // Set the minimum laser range threshold using rosparam
        nh.param<double>("min_laser_range", min_laser_range, DEFAULT_MIN_RANGE);

        initializeTransform();
    }

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& laser_msg) {
        // Filter the laser scan based on the minimum range threshold
        sensor_msgs::LaserScan filtered_laser_msg = *laser_msg;
        for (size_t i = 0; i < laser_msg->ranges.size(); ++i) {
            if (filtered_laser_msg.ranges[i] < min_laser_range) {
                filtered_laser_msg.ranges[i] = std::numeric_limits<float>::infinity();
            }
        }

        // Subtract the map from the laser scan
        subtractMap(filtered_laser_msg);

        // Publish the filtered laser scan
        filtered_laser_pub.publish(filtered_laser_msg);
    }

    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& map_msg) {
        // Store the global map
        global_map = *map_msg;
    }

    void subtractMap(sensor_msgs::LaserScan& laser_scan) {
        // Check if the transform has been initialized
        if (!global_map_to_laser_transform_initialized) {
            ROS_WARN("Transform not initialized. Skipping laser scan subtraction.");
            return;
        }

        // Create a placeholder for the transformed point
        geometry_msgs::PointStamped transformed_point;

        // Iterate through the laser scan data and subtract corresponding points from the global map
        for (size_t i = 0; i < laser_scan.ranges.size(); ++i) {
            double range = laser_scan.ranges[i];

            // Skip invalid ranges
            if (std::isfinite(range)) {
                // Calculate the corresponding point in the laser frame
                double angle = laser_scan.angle_min + i * laser_scan.angle_increment;
                geometry_msgs::PointStamped laser_point;
                laser_point.header = laser_scan.header;
                laser_point.point.x = range * cos(angle);
                laser_point.point.y = range * sin(angle);

                try {
                    // Transform the point to the global map frame
                    tf2::doTransform(laser_point, transformed_point, transformStamped);

                    // Mark or remove the corresponding point in the global map with tolerance
                    updateMap(transformed_point, map_subtraction_tolerance);

                } catch (tf2::TransformException& ex) {
                    ROS_WARN("Failed to transform point: %s", ex.what());
                    continue;
                }
            }
        }
    }

    void updateMap(const geometry_msgs::PointStamped& global_point, double tolerance) {
        // Determine the corresponding cell in the global map
        int map_x = (global_point.point.x - global_map.info.origin.position.x) / global_map.info.resolution;
        int map_y = (global_point.point.y - global_map.info.origin.position.y) / global_map.info.resolution;

        // Check if the cell is within the map bounds
        if (map_x >= 0 && map_x < global_map.info.width &&
            map_y >= 0 && map_y < global_map.info.height) {
            // Update the cell value based on your requirements and tolerance
            // For example, set it to a specific occupancy value or mark it as an obstacle only if it's occupied
            if (global_map.data[map_y * global_map.info.width + map_x] == 100) {
                global_map.data[map_y * global_map.info.width + map_x] = 0;
            }
        }
    }

private:
    ros::NodeHandle nh;
    ros::Subscriber laser_sub;
    ros::Subscriber map_sub;
    ros::Publisher filtered_laser_pub;
    double min_laser_range;
    double map_subtraction_tolerance;
    nav_msgs::OccupancyGrid global_map;

    bool global_map_to_laser_transform_initialized;
    tf2::Transform global_map_to_laser_transform;  // The transform from the global map frame to the laser frame
    geometry_msgs::TransformStamped transformStamped;

    void initializeTransform() {
        tf2_ros::Buffer tfBuffer;
        tf2_ros::TransformListener tfListener(tfBuffer);

        // Wait for the transform between "map" and "base_laser_link"
        try {
            transformStamped =
                tfBuffer.lookupTransform("base_laser_link", "map", ros::Time(0));
            
            // Convert the geometry_msgs::TransformStamped to tf2::Transform
            tf2::fromMsg(transformStamped.transform, global_map_to_laser_transform);

            // Set the initialization flag
            global_map_to_laser_transform_initialized = true;

        } catch (tf2::TransformException& ex) {
            ROS_WARN("Failed to initialize transform: %s", ex.what());
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "custom_laser_filter");
    LaserFilterNode laser_filter;

    ros::spin();

    return 0;
}
