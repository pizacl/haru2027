#include <haru27_perception/rgbd_detector.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cstring>
#include <deque>

namespace {
using namespace haru27_perception;
using haru27_navigation::Pose;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Field = sensor_msgs::msg::PointField;
using Int = std::int64_t;

template <typename Message>
Int stamp(const Message& m) { return rclcpp::Time(m.header.stamp).nanoseconds(); }

// All images stay on the robot. The only published cloud contains one centre
// per accepted target, in the same field frame as the interpolated odometry.
class RgbdNode final : public rclcpp::Node {
 public:
  RgbdNode() : Node("rgbd_node") {
    RgbdMount mount;
    mount.x = declare_parameter("mount_x", mount.x);
    mount.y = declare_parameter("mount_y", mount.y);
    mount.z = declare_parameter("mount_z", mount.z);
    mount.yaw = declare_parameter("mount_yaw", mount.yaw);
    mount.down = declare_parameter("mount_down", mount.down);
    detector_ = RgbdDetector(mount);
    scale_ = declare_parameter("depth_scale", .001);
    if (!(scale_ > 0 && std::isfinite(scale_))) throw std::invalid_argument("invalid depth_scale");
    const auto qos = rclcpp::SensorDataQoS();
    targets_ = create_publisher<Cloud>("red/targets", 1);
    info_sub_ = create_subscription<Info>("camera/camera/color/camera_info", qos,
        [this](Info::ConstSharedPtr m) { info_ = std::move(m); process(); });
    color_sub_ = create_subscription<Image>("camera/camera/color/image_raw", qos,
        [this](Image::ConstSharedPtr m) { color_ = std::move(m); process(); });
    depth_sub_ = create_subscription<Image>("camera/camera/aligned_depth_to_color/image_raw", qos,
        [this](Image::ConstSharedPtr m) { depth_ = std::move(m); process(); });
    odom_sub_ = create_subscription<Odom>("red/odom", qos, [this](Odom::ConstSharedPtr m) {
      if (!poses_.empty() && (stamp(*m) <= stamp(*poses_.back()) ||
          m->header.frame_id != poses_.back()->header.frame_id)) {
        poses_.clear();
        color_.reset();
        depth_.reset();
      }
      poses_.push_back(std::move(m));
      while (poses_.size() > 512 || stamp(*poses_.back())-stamp(*poses_.front()) > 500000000)
        poses_.pop_front();
      process();
    });
  }

 private:
  static Pose pose(const Odom& odom) {
    const auto& p = odom.pose.pose;
    const auto& q = p.orientation;
    return {p.position.x, p.position.y, std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))};
  }

  std::optional<Pose> sample(Int t) const {
    for (std::size_t i = 0; i < poses_.size(); ++i) {
      const auto& next = *poses_[i];
      if (stamp(next) == t) return pose(next);
      if (stamp(next) < t) continue;
      if (!i) break;
      const auto& prev = *poses_[i-1];
      const Int gap = stamp(next)-stamp(prev);
      if (gap > 20000000) break;
      const double a = double(t-stamp(prev))/gap;
      const auto p = pose(prev), q = pose(next);
      return Pose{p.x+a*(q.x-p.x), p.y+a*(q.y-p.y),
                  p.yaw+a*std::remainder(q.yaw-p.yaw, 6.283185307179586)};
    }
    return {};
  }

  void process() {
    if (!color_ || !depth_ || !info_ || poses_.empty()) return;
    const auto& c = *color_;
    const auto& d = *depth_;
    const auto& k = info_->k;
    if (std::abs(stamp(c)-stamp(d)) > 5000000 || stamp(c) > stamp(*poses_.back())) return;
    const auto t = stamp(c);
    const auto p = sample(t);
    if (p && std::isfinite(p->x+p->y+p->yaw) && t > 0 && c.width > 0 && c.height > 0 &&
        c.width <= 4096 && c.height <= 2160 && c.width == info_->width && c.height == info_->height &&
        c.header.frame_id == info_->header.frame_id && c.header.frame_id == d.header.frame_id &&
        d.width == c.width && d.height == c.height && d.encoding == "16UC1" &&
        (c.encoding == "rgb8" || c.encoding == "bgr8") && c.step >= 3*c.width && d.step >= 2*c.width &&
        d.data.size() == std::size_t(d.step)*d.height && c.data.size() == std::size_t(c.step)*c.height &&
        k[0] > 0 && k[4] > 0 && std::isfinite(k[0]+k[4]+k[2]+k[5])) {
      rgb_.resize(c.width*c.height*3);
      z_.resize(c.width*c.height);
      for (unsigned y = 0; y < c.height; ++y) {
        auto* rgb = rgb_.data()+3*y*c.width;
        const auto* row = d.data.data()+std::size_t(y)*d.step;
        std::memcpy(rgb, c.data.data()+std::size_t(y)*c.step, c.width*3);
        for (unsigned x = 0; x < c.width; ++x) {
          if (c.encoding == "bgr8") std::swap(rgb[3*x], rgb[3*x+2]);
          z_[y*c.width+x] = d.is_bigendian ? (row[2*x]<<8)|row[2*x+1] : row[2*x]|(row[2*x+1]<<8);
        }
      }
      detect({int(c.width), int(c.height), k[0], k[4], k[2], k[5],
              rgb_.data(), z_.data(), scale_}, *p);
    }
    color_.reset();
    depth_.reset();
  }

  void detect(const RgbdImageView& im, Pose p) {
    auto points = detector_.balls(im, p);
    const auto balls = points.size();
    // Restrict the rim search to the nearest lane when entering a trench.
    const int lane = std::clamp(int(std::lround((3.-p.y)*.5)), 0, 3);
    const double lane_y = 3.-2.*lane;
    if (std::abs(p.y-lane_y) < .65) {
      if (auto f = detector_.front(im, p, lane_y)) points.push_back(*f);
    }
    Cloud out;
    out.header.stamp = color_->header.stamp;
    out.header.frame_id = poses_.back()->header.frame_id;
    out.height = 1;
    out.is_dense = true;
    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2Fields(5, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
        "z", 1, Field::FLOAT32, "kind", 1, Field::UINT32, "support", 1, Field::UINT32);
    mod.resize(points.size());
    if (!points.empty()) {
      sensor_msgs::PointCloud2Iterator<float> xyz(out, "x");
      sensor_msgs::PointCloud2Iterator<std::uint32_t> kind(out, "kind");
      for (std::size_t i = 0; i < points.size(); ++i, ++xyz, ++kind) {
        xyz[0] = points[i].x;
        xyz[1] = points[i].y;
        xyz[2] = i < balls ? .0325f : .35f;
        kind[0] = i < balls ? 0 : 1;
        kind[1] = points[i].support;
      }
    }
    targets_->publish(out);
  }

  RgbdDetector detector_;
  double scale_;
  std::vector<std::uint8_t> rgb_;
  std::vector<std::uint16_t> z_;
  std::deque<Odom::ConstSharedPtr> poses_;
  Info::ConstSharedPtr info_;
  Image::ConstSharedPtr color_, depth_;
  rclcpp::Subscription<Image>::SharedPtr color_sub_, depth_sub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Publisher<Cloud>::SharedPtr targets_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RgbdNode>());
  rclcpp::shutdown();
}
