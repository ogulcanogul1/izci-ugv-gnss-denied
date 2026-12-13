#ifndef IZCI_MAPPING__OCCUPANCY_GRID_MAPPER_HPP_
#define IZCI_MAPPING__OCCUPANCY_GRID_MAPPER_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace izci_mapping
{

class LogOddsGridCore
{
public:
  LogOddsGridCore(
    double resolution = 0.05,
    int width = 480,
    int height = 400,
    double origin_x = -12.0,
    double origin_y = -10.0,
    double p_occ = 0.70,
    double p_free = 0.35,
    double l_min = -4.0,
    double l_max = 4.0);

  // Dünya koordinatını (wx, wy) satır/sütun indeksine (gx, gy) çevirir; sınır dışıysa false döner
  bool worldToGrid(double wx, double wy, int & gx, int & gy) const;

  // Tüm 8 oktantta çalışan tamsayı Bresenham çizgi algoritması
  static std::vector<std::pair<int, int>> bresenhamLine(int x0, int y0, int x1, int y1);

  // Tek bir LiDAR ışını boyunca boş hücrelere l_free, vuruş hücresine l_occ uygular
  void traceLaserRay(
    double sensor_wx,
    double sensor_wy,
    double hit_wx,
    double hit_wy,
    bool hit_obstacle);

  // ROS 2 OccupancyGrid data dizisi (-1: Unknown, 0..100: doluluk yüzdesi)
  std::vector<int8_t> toOccupancyGridData() const;

  double resolution() const {return resolution_;}
  int width() const {return width_;}
  int height() const {return height_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}
  double logOddsAt(int gx, int gy) const;

private:
  void updateCell(int gx, int gy, double delta_l);

  double resolution_;
  int width_;
  int height_;
  double origin_x_;
  double origin_y_;
  double l_occ_;
  double l_free_;
  double l_min_;
  double l_max_;

  std::vector<double> log_odds_;
  std::vector<bool> observed_;
};

class OccupancyGridMapperNode : public rclcpp::Node
{
public:
  explicit OccupancyGridMapperNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  std::string map_frame_{"odom"};
  std::unique_ptr<LogOddsGridCore> grid_core_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
};

}  // namespace izci_mapping

#endif  // IZCI_MAPPING__OCCUPANCY_GRID_MAPPER_HPP_
