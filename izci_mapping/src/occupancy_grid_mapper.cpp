#include "izci_mapping/occupancy_grid_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>

namespace izci_mapping
{

LogOddsGridCore::LogOddsGridCore(
  double resolution,
  int width,
  int height,
  double origin_x,
  double origin_y,
  double p_occ,
  double p_free,
  double l_min,
  double l_max)
: resolution_(resolution),
  width_(width),
  height_(height),
  origin_x_(origin_x),
  origin_y_(origin_y),
  l_occ_(std::log(p_occ / (1.0 - p_occ))),
  l_free_(std::log(p_free / (1.0 - p_free))),
  l_min_(l_min),
  l_max_(l_max),
  log_odds_(static_cast<size_t>(width) * static_cast<size_t>(height), 0.0),
  observed_(static_cast<size_t>(width) * static_cast<size_t>(height), false)
{
}

bool LogOddsGridCore::worldToGrid(double wx, double wy, int & gx, int & gy) const
{
  gx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
  gy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
  return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
}

std::vector<std::pair<int, int>> LogOddsGridCore::bresenhamLine(
  int x0, int y0, int x1, int y1)
{
  std::vector<std::pair<int, int>> cells;
  const int dx = std::abs(x1 - x0);
  const int dy = -std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;

  int x = x0;
  int y = y0;
  while (true) {
    cells.emplace_back(x, y);
    if (x == x1 && y == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y += sy;
    }
  }
  return cells;
}

void LogOddsGridCore::updateCell(int gx, int gy, double delta_l)
{
  if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) {
    return;
  }
  const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(width_) +
    static_cast<size_t>(gx);
  log_odds_[idx] = std::clamp(log_odds_[idx] + delta_l, l_min_, l_max_);
  observed_[idx] = true;
}

void LogOddsGridCore::traceLaserRay(
  double sensor_wx,
  double sensor_wy,
  double hit_wx,
  double hit_wy,
  bool hit_obstacle)
{
  int sx = 0;
  int sy = 0;
  if (!worldToGrid(sensor_wx, sensor_wy, sx, sy)) {
    return;
  }

  const int hx = static_cast<int>(std::floor((hit_wx - origin_x_) / resolution_));
  const int hy = static_cast<int>(std::floor((hit_wy - origin_y_) / resolution_));

  const auto cells = bresenhamLine(sx, sy, hx, hy);
  if (cells.empty()) {
    return;
  }

  for (size_t i = 0; i + 1 < cells.size(); ++i) {
    updateCell(cells[i].first, cells[i].second, l_free_);
  }

  const auto & last = cells.back();
  updateCell(last.first, last.second, hit_obstacle ? l_occ_ : l_free_);
}

double LogOddsGridCore::logOddsAt(int gx, int gy) const
{
  const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(width_) +
    static_cast<size_t>(gx);
  return log_odds_[idx];
}

std::vector<int8_t> LogOddsGridCore::toOccupancyGridData() const
{
  std::vector<int8_t> data(log_odds_.size(), -1);
  for (size_t i = 0; i < log_odds_.size(); ++i) {
    if (!observed_[i]) {
      data[i] = -1;
      continue;
    }
    const double prob = 1.0 / (1.0 + std::exp(-log_odds_[i]));
    data[i] = static_cast<int8_t>(std::lround(100.0 * prob));
  }
  return data;
}

OccupancyGridMapperNode::OccupancyGridMapperNode(const rclcpp::NodeOptions & options)
: Node("occupancy_grid_mapper", options)
{
  map_frame_ = declare_parameter<std::string>("map_frame", "odom");
  const double resolution = declare_parameter<double>("resolution", 0.05);
  const int width = declare_parameter<int>("width", 480);
  const int height = declare_parameter<int>("height", 400);
  const double origin_x = declare_parameter<double>("origin_x", -12.0);
  const double origin_y = declare_parameter<double>("origin_y", -10.0);

  grid_core_ = std::make_unique<LogOddsGridCore>(
    resolution, width, height, origin_x, origin_y);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&OccupancyGridMapperNode::scanCallback, this, std::placeholders::_1));

  map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/izci/map_custom",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

  RCLCPP_INFO(
    get_logger(),
    "OccupancyGridMapper baslatildi (frame=%s, %dx%d @ %.2f m)",
    map_frame_.c_str(), width, height, resolution);
}

void OccupancyGridMapperNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  geometry_msgs::msg::TransformStamped tf_stamped;
  try {
    tf_stamped = tf_buffer_->lookupTransform(
      map_frame_,
      msg->header.frame_id,
      msg->header.stamp,
      tf2::durationFromSec(0.05));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "TF bekleniyor (%s <- %s): %s",
      map_frame_.c_str(), msg->header.frame_id.c_str(), ex.what());
    return;
  }

  const double sensor_wx = tf_stamped.transform.translation.x;
  const double sensor_wy = tf_stamped.transform.translation.y;

  tf2::Quaternion q(
    tf_stamped.transform.rotation.x,
    tf_stamped.transform.rotation.y,
    tf_stamped.transform.rotation.z,
    tf_stamped.transform.rotation.w);
  double roll = 0.0;
  double pitch = 0.0;
  double sensor_yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, sensor_yaw);

  constexpr float kMaxRangeEps = 0.05F;
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float r = msg->ranges[i];
    if (!std::isfinite(r) || r < msg->range_min) {
      continue;
    }

    const bool hit_obstacle = r < (msg->range_max - kMaxRangeEps);
    const double eff_r = hit_obstacle ? static_cast<double>(r) : static_cast<double>(msg->range_max);
    const double ray_angle = sensor_yaw + static_cast<double>(msg->angle_min) +
      static_cast<double>(i) * static_cast<double>(msg->angle_increment);

    const double hit_wx = sensor_wx + eff_r * std::cos(ray_angle);
    const double hit_wy = sensor_wy + eff_r * std::sin(ray_angle);
    grid_core_->traceLaserRay(sensor_wx, sensor_wy, hit_wx, hit_wy, hit_obstacle);
  }

  nav_msgs::msg::OccupancyGrid grid_msg;
  grid_msg.header.stamp = msg->header.stamp;
  grid_msg.header.frame_id = map_frame_;
  grid_msg.info.map_load_time = msg->header.stamp;
  grid_msg.info.resolution = static_cast<float>(grid_core_->resolution());
  grid_msg.info.width = static_cast<uint32_t>(grid_core_->width());
  grid_msg.info.height = static_cast<uint32_t>(grid_core_->height());
  grid_msg.info.origin.position.x = grid_core_->originX();
  grid_msg.info.origin.position.y = grid_core_->originY();
  grid_msg.info.origin.orientation.w = 1.0;
  grid_msg.data = grid_core_->toOccupancyGridData();

  map_pub_->publish(grid_msg);
}

}  // namespace izci_mapping

RCLCPP_COMPONENTS_REGISTER_NODE(izci_mapping::OccupancyGridMapperNode)
