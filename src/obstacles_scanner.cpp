#include "geometry_msgs/Point32.h"
#include "ros/ros.h"
#include "sensor_msgs/LaserScan.h"
#include <sensor_msgs/PointCloud.h>

#define DEFAULT_DIST_THRESHOLD 0.05

geometry_msgs::Point32
getCentroid(const std::vector<geometry_msgs::Point32> &datapoints) {
  float x = 0;
  float y = 0;
  for (int i = 0; i < datapoints.size(); i++) {
    x += datapoints[i].x;
    y += datapoints[i].y;
  }

  geometry_msgs::Point32 point;
  point.x = x / datapoints.size();
  point.y = y / datapoints.size();
  return point;
}

std::vector<std::vector<geometry_msgs::Point32>>
getClusterPoints(const std::vector<geometry_msgs::Point32> &points,
                 const std::vector<int> &labels, int k) {

  std::vector<std::vector<geometry_msgs::Point32>> pointsArray;

  pointsArray.resize(k);

  for (int i = 0; i < points.size(); i++) {
    const auto &point = points[i];
    int clusterIndex = labels[i] - 1;
    pointsArray[clusterIndex].push_back(point);
  }
  return pointsArray;
}

std::vector<geometry_msgs::Point32>
getCentroids(const std::vector<geometry_msgs::Point32> &points,
             const std::vector<int> &labels, int k) {
  const auto &pointsArray = getClusterPoints(points, labels, k);

  std::vector<geometry_msgs::Point32> centroids;
  for (const auto &points_ : pointsArray) {
    centroids.push_back(getCentroid(points_));
  }
  return centroids;
}

int clustering(const std::vector<geometry_msgs::Point32> &datapoints,
               std::vector<int> &labels, float distance_thres = 0.1) {

  int size = datapoints.size();

  int clusterIdx = 0;

  for (int i = 0; i < size; i++) {
    if (labels[i] == 0) {
      bool flag = false;
      for (int j = 0; j < size; j++) {
        if (labels[j] != 0 && j != i &&
            sqrt(pow(datapoints[i].x - datapoints[j].x, 2) +
                 pow(datapoints[i].y - datapoints[j].y, 2)) < distance_thres) {
          labels[i] = labels[j];
          flag = true;
          break;
        }
      }
      if (flag == false) {
        clusterIdx++;
        labels[i] = clusterIdx;
        for (int j = 0; j < size; j++) {
          if (labels[j] == 0 && j != i &&
              sqrt(pow(datapoints[i].x - datapoints[j].x, 2) +
                   pow(datapoints[i].y - datapoints[j].y, 2)) <
                  distance_thres) {
            labels[j] = labels[i];
          }
        }
      }
    }
  }

  return clusterIdx;
}


class Obstacles {
public:
  Obstacles() {
    _sub_ = nh_.subscribe("/filtered_scan", 1, &Obstacles::scanCallback, this);
    _pub_ = nh_.advertise<sensor_msgs::PointCloud>("/obstacles", 10);
  }

  void getAllPoints(const sensor_msgs::LaserScan::ConstPtr &scan_msg,
                    std::vector<geometry_msgs::Point32> &points) {
    for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
      float range = scan_msg->ranges[i];
      float angle = scan_msg->angle_min + (i * scan_msg->angle_increment);

      if (!std::isfinite(range)) {
        continue;
      }

      geometry_msgs::Point32 point;
      point.x = range * cos(angle);
      point.y = range * sin(angle);
      point.z = 0;

      points.push_back(point);
    }
  }

  sensor_msgs::PointCloud
  getPointCloud(const std::vector<geometry_msgs::Point32> &obstacleCentroids) {

    sensor_msgs::PointCloud cloud;
    cloud.header.frame_id = "base_link";
    cloud.points = obstacleCentroids;

    // Colorize:
    cloud.channels.resize(1);
    cloud.channels[0].name = "rgb";
    cloud.channels[0].values.resize(cloud.points.size(), 0.8); // Feet points

    return cloud;
  }

  void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg) {
    std::vector<geometry_msgs::Point32> points;
    getAllPoints(scan_msg, points);
    std::vector<int> labels(points.size(), 0);

    double dist_threshold;
    ros::param::param<double>("dist_threshold", dist_threshold, DEFAULT_DIST_THRESHOLD);

    int obstacle_num = clustering(points, labels, dist_threshold);
    std::vector<geometry_msgs::Point32> obstacleCentroids =
        getCentroids(points, labels, obstacle_num);

    // std::vector<int> personLabels(feetCentroids.size(), 0);
    // int person_num = clustering(feetCentroids, personLabels, 0.8);
    // std::vector<geometry_msgs::Point32> obstacleCentroids =
    //     getCentroids(feetCentroids, personLabels, person_num);

    ROS_INFO("Number of obstacles: %d", obstacle_num);

    for (int i = 0; i < obstacleCentroids.size(); i++) {
      const auto &obstacleCentroid = obstacleCentroids[i];
      ROS_INFO("obstacle %d: (%f, %f)", i + 1, obstacleCentroid.x,
               obstacleCentroid.y);
    }
    _pub_.publish(getPointCloud(obstacleCentroids));
    ROS_INFO("PointCloud published to: /obstacles");
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber _sub_;
  ros::Publisher _pub_;
};


int main(int argc, char **argv) {
  ros::init(argc, argv, "obstacles");
  Obstacles converter;
  ros::spin();
  return 0;
}
