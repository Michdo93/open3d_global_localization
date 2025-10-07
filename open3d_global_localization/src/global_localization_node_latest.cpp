// global_loc.cpp
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>

#include <tf2/time.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <open3d/Open3D.h>

#include "open3d_conversions/open3d_conversions.hpp"
#include "open3d_registration/open3d_registration.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

class KalmanFilter {
public:
  void init(double processVar, double measVar, double posteri = 0.0,
            double posteriErr = 1.0) {
    q_ = processVar;
    r_ = measVar;
    x_ = posteri;
    p_ = posteriErr;
  }
  void push(double z) {
    double x_pri = x_, p_pri = p_ + q_;
    double k = p_pri / (p_pri + r_);
    x_ = x_pri + k * (z - x_pri);
    p_ = (1.0 - k) * p_pri;
  }
  double value() const { return x_; }

private:
  double q_{0.0}, r_{0.0}, x_{0.0}, p_{1.0};
};

static inline double rotAngleDeg(const Eigen::Matrix3d &R) {
  double tr = std::clamp(R.trace(), -1.0, 3.0);
  double cos_theta = (tr - 1.0) * 0.5;
  cos_theta = std::clamp(cos_theta, -1.0, 1.0);
  return std::abs(180.0 / M_PI * std::acos(cos_theta));
}

struct TimedCloud {
  open3d::geometry::PointCloud pcd;
  std::string frame_id;
  rclcpp::Time stamp;
};

class GlobalLocalizationNode : public rclcpp::Node {
public:
  GlobalLocalizationNode() : Node("global_loc_node") {
    // --- Parameters ---
    path_map_ = declare_parameter<std::string>("path_map", "");
    voxelsize_coarse_ = declare_parameter<double>("voxelsize_coarse", 0.2);
    voxelsize_fine_ = declare_parameter<double>("voxelsize_fine", 0.05);
    threshold_fitness_ = declare_parameter<double>("threshold_fitness", 0.80);
    threshold_fitness_init_ =
        declare_parameter<double>("threshold_fitness_init", 0.95);
    queue_maxsize_ = declare_parameter<int>("pcd_queue_maxsize", 5);
    maxpoints_source_ = declare_parameter<int>("maxpoints_source", 50000);
    maxpoints_target_ = declare_parameter<int>("maxpoints_target", 200000);
    loc_frequency_s_ = declare_parameter<double>("loc_frequence", 2.0);
    confidence_loc_th_ = declare_parameter<double>("confidence_loc_th", 0.6);
    dis_updatemap_ = declare_parameter<double>("dis_updatemap", 5.0);
    save_scan_ = declare_parameter<bool>("save_scan", false);

    // Reset / gating params (new)
    reset_warmup_scans_param_ = declare_parameter<int>("reset_warmup_scans", 3);
    max_step_m_ = declare_parameter<double>("max_step_m", 0.50);
    max_step_deg_ = declare_parameter<double>("max_step_deg", 5.0);

    // Submap visualization params (new)
    submap_extent_xy_ = declare_parameter<double>("submap_extent_xy", 15.0);
    submap_extent_z_ = declare_parameter<double>("submap_extent_z", 5.0);

    // Initial pose [x, y, z, roll, pitch, yaw] (radians)
    auto init_list = declare_parameter<std::vector<double>>(
        "initialpose", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    if (init_list.size() == 6) {
      const double x = init_list[0], y = init_list[1], z = init_list[2];
      const double roll = init_list[3], pitch = init_list[4],
                   yaw = init_list[5];
      Eigen::AngleAxisd Rx(roll, Eigen::Vector3d::UnitX());
      Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
      Eigen::AngleAxisd Rz(yaw, Eigen::Vector3d::UnitZ());
      Eigen::Matrix3d R = (Rz * Ry * Rx).toRotationMatrix();
      mat_initialpose_.setIdentity();
      mat_initialpose_.block<3, 3>(0, 0) = R;
      mat_initialpose_.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
    }

    // TF buffer/listener + broadcasters
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    tf_static_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    // Publishers (latched /map)
    auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_map_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/map", latched_qos);

    // Sensor-like QoS for live clouds
    auto sensor_qos = rclcpp::SensorDataQoS();
    pub_submap_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/submap", sensor_qos);
    pub_scan2map_ = create_publisher<sensor_msgs::msg::PointCloud2>("/scan2map",
                                                                    sensor_qos);
    pub_scan_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/scan", sensor_qos);

    // Pose/Odom outputs
    pub_baselink2map_ =
        create_publisher<nav_msgs::msg::Odometry>("/baselink2map", 10);
    pub_baselink2map_kalman_ =
        create_publisher<nav_msgs::msg::Odometry>("/baselink2map_kalman", 10);
    pub_motionlink2map_ =
        create_publisher<nav_msgs::msg::Odometry>("/motion_link/odom", 10);
    pub_odom2map_ = create_publisher<nav_msgs::msg::Odometry>("/odom2map", 10);
    pub_odom2map_kalman_ =
        create_publisher<nav_msgs::msg::Odometry>("/odom2map_kalman", 10);
    pub_localization_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/localization_3d", 1);
    pub_loc_confidence_ = create_publisher<std_msgs::msg::Float32>(
        "/localization_3d_confidence", 1);
    pub_loc_delay_ms_ = create_publisher<std_msgs::msg::Float32>(
        "/localization_3d_delay_ms", 1);

    // Subscriptions
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", rclcpp::SensorDataQoS(),
        std::bind(&GlobalLocalizationNode::odomCb, this, _1));
    sub_scan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", rclcpp::SensorDataQoS(),
        std::bind(&GlobalLocalizationNode::scanCb, this, _1));
    sub_initialpose_ =
        create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10,
            std::bind(&GlobalLocalizationNode::initialPoseCb, this, _1));

    // Init matrices
    mat_baselink2odom_.setIdentity();
    mat_odom2map_.setIdentity();
    mat_odom2map_kalman_.setIdentity();
    mat_baselink2map_.setIdentity();
    mat_initialpose_.setIdentity();
    last_loc_ = Eigen::Vector3d(0, 0, -5000);

    // Load map
    pcd_map_ori_ = std::make_shared<open3d::geometry::PointCloud>();
    pcd_map_coarse_ = std::make_shared<open3d::geometry::PointCloud>();
    pcd_map_fine_ = std::make_shared<open3d::geometry::PointCloud>();
    pcd_map_cur_ = std::make_shared<open3d::geometry::PointCloud>();
    pcd_scan_cur_ = std::make_shared<open3d::geometry::PointCloud>();

    if (path_map_.empty() ||
        !open3d::io::ReadPointCloud(path_map_, *pcd_map_ori_)) {
      RCLCPP_FATAL(get_logger(), "Failed to read map at '%s'",
                   path_map_.c_str());
      throw std::runtime_error("map load failed");
    }
    pcd_map_ori_->PaintUniformColor({1, 0, 0});

    pcd_map_coarse_ = pcd_map_ori_->VoxelDownSample(voxelsize_coarse_);
    pcd_map_coarse_->EstimateNormals(
        open3d::geometry::KDTreeSearchParamHybrid(voxelsize_coarse_ * 2, 30));

    pcd_map_fine_ = pcd_map_ori_->VoxelDownSample(voxelsize_fine_);
    pcd_map_fine_->EstimateNormals(
        open3d::geometry::KDTreeSearchParamHybrid(voxelsize_fine_ * 2, 30));

    // Publish coarse map once (latched)
    {
      sensor_msgs::msg::PointCloud2 pc2_map;
      open3d_conversions::open3dToRos(*pcd_map_coarse_, pc2_map);
      pc2_map.header.frame_id = "map";
      pc2_map.header.stamp = this->now();
      pub_map_->publish(pc2_map);
    }

    // Start the localization worker thread
    worker_ = std::thread([this] { this->localizationLoop(); });
  }

  ~GlobalLocalizationNode() override {
    {
      std::scoped_lock lk(exit_mtx_);
      exiting_ = true;
    }
    if (worker_.joinable())
      worker_.join();
  }

private:
  // ---------- Callbacks ----------
  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg) {
    {
      std::scoped_lock lk(ts_mtx_);
      last_odom_stamp_ = msg->header.stamp;
    }
    // Pose msg -> Eigen
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    tf2::fromMsg(msg->pose.pose, iso);
    Eigen::Matrix4d mat_imulink2odom = iso.matrix();

    // If you have imu_link->base_link extrinsic, apply it; otherwise identity
    Eigen::Matrix4d mat_imulink2baselink = Eigen::Matrix4d::Identity();
    mat_baselink2odom_ = mat_imulink2odom * mat_imulink2baselink.inverse();

    // baselink->map
    mat_baselink2map_ = mat_odom2map_ * mat_baselink2odom_;

    // Publish baselink->map odom
    nav_msgs::msg::Odometry bl2map;
    Eigen::Isometry3d iso_bl2map = Eigen::Isometry3d::Identity();
    iso_bl2map.matrix() = mat_baselink2map_;
    bl2map.pose.pose = tf2::toMsg(iso_bl2map);
    bl2map.header.frame_id = "map";
    bl2map.child_frame_id = "base_link";
    bl2map.header.stamp = msg->header.stamp;
    pub_baselink2map_->publish(bl2map);

    // Publish odom->map odom
    nav_msgs::msg::Odometry odom2map;
    Eigen::Isometry3d iso_o2m = Eigen::Isometry3d::Identity();
    iso_o2m.matrix() = mat_odom2map_;
    odom2map.pose.pose = tf2::toMsg(iso_o2m);
    odom2map.header.frame_id = "map";
    odom2map.child_frame_id = "odom";
    odom2map.header.stamp = msg->header.stamp;
    pub_odom2map_->publish(odom2map);

    // Broadcast TF map->odom
    geometry_msgs::msg::TransformStamped ts = tf2::eigenToTransform(iso_o2m);
    ts.header.stamp = msg->header.stamp;
    ts.header.frame_id = "map";
    ts.child_frame_id = "odom";
    tf_broadcaster_->sendTransform(ts);

    // Confidence + latency (filled by localization loop)
    if (loc_initialized_) {
      std_msgs::msg::Float32 conf;
      conf.data = static_cast<float>(current_fitness_);
      pub_loc_confidence_->publish(conf);
      std_msgs::msg::Float32 delay;
      delay.data = static_cast<float>(
          (this->now() - msg->header.stamp).seconds() * 1000.0);
      pub_loc_delay_ms_->publish(delay);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = msg->header.stamp;
      pose.pose = tf2::toMsg(iso_bl2map); // same as baselink->map
      pub_localization_pose_->publish(pose);
    }
  }

  void scanCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    // Republish raw scan for visualization
    pub_scan_->publish(*msg);

    TimedCloud tc;
    open3d_conversions::rosToOpen3d(msg, tc.pcd);
    tc.frame_id = msg->header.frame_id;
    tc.stamp = msg->header.stamp;

    std::scoped_lock lk(scan_mtx_);
    if (scan_queue_.size() >= static_cast<size_t>(queue_maxsize_)) {
      scan_queue_.pop();
    }
    scan_queue_.push(std::move(tc));
  }

  void initialPoseCb(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    tf2::fromMsg(msg->pose.pose, iso);
    {
      std::scoped_lock lk(odom2map_mtx_);
      mat_initialpose_ = iso.matrix();
      mat_odom2map_ = mat_initialpose_; // seed TF to your new guess
    }
    // Clear old scans so ICP won't pull us back with stale data
    {
      std::scoped_lock lk(scan_mtx_);
      std::queue<TimedCloud> empty;
      std::swap(scan_queue_, empty);
    }
    // Enter reset mode: wait for fresh scans, require higher fitness
    warmup_scans_needed_ = reset_warmup_scans_param_;
    reset_mode_ = true;
    RCLCPP_INFO(get_logger(),
                "Initial pose set. Reset mode enabled (warmup_scans=%d).",
                reset_warmup_scans_param_);
  }

  // ---------- Worker ----------
  void localizationLoop() {
    // Simple bootstrap: wait for first scan
    rclcpp::Rate r(10.0);
    while (rclcpp::ok()) {
      {
        std::scoped_lock lk(scan_mtx_);
        if (!scan_queue_.empty())
          break;
      }
      r.sleep();
    }

    // Initialize with provided initial pose
    {
      std::scoped_lock lk(odom2map_mtx_);
      mat_odom2map_ = mat_initialpose_;
    }

    loc_initialized_ = true;

    // Main loop
    rclcpp::Rate loop(1.0 / std::max(0.1, loc_frequency_s_));
    while (rclcpp::ok()) {
      // Pull latest timed scan
      TimedCloud tc;
      {
        std::scoped_lock lk(scan_mtx_);
        if (scan_queue_.empty()) {
          loop.sleep();
          continue;
        }
        tc = scan_queue_.back();
      }

      // Warmup after reset: wait for a few fresh scans
      if (reset_mode_ && warmup_scans_needed_ > 0) {
        --warmup_scans_needed_;
        loop.sleep();
        continue;
      }

      // Make source/target clouds
      std::shared_ptr<open3d::geometry::PointCloud> source(
          new open3d::geometry::PointCloud(tc.pcd));
      std::shared_ptr<open3d::geometry::PointCloud> target(
          new open3d::geometry::PointCloud(*pcd_map_fine_));

      // Downsample
      *source = *source->VoxelDownSample(voxelsize_fine_);
      if (source->points_.size() > static_cast<size_t>(maxpoints_source_)) {
        source = source->RandomDownSample(double(maxpoints_source_) /
                                          source->points_.size());
      }
      if (target->points_.size() > static_cast<size_t>(maxpoints_target_)) {
        target = target->RandomDownSample(double(maxpoints_target_) /
                                          target->points_.size());
      }

      // Current map_T_odom
      Eigen::Matrix4d map_T_odom_now;
      {
        std::scoped_lock lk(odom2map_mtx_);
        map_T_odom_now = mat_odom2map_;
      }

      // Lookup odom_T_src at the scan timestamp
      Eigen::Matrix4d odom_T_src;
      if (!lookupEigenTF("odom", tc.frame_id, tc.stamp, odom_T_src)) {
        // Fallback to base_link if needed
        if (!lookupEigenTF("odom", "base_link", tc.stamp, odom_T_src)) {
          odom_T_src.setIdentity();
        }
      }

      // Motion-aware ICP guess: map_T_src_guess = map_T_odom * odom_T_src
      Eigen::Matrix4d map_T_src_guess = map_T_odom_now * odom_T_src;

      // ICP around the guess
      auto result = pcd_tools::RegistrationIcp(
          source, target, voxelsize_fine_ * 2.0, map_T_src_guess,
          /*point-to-plane*/ 1, /*iters*/ 30);

      // Evaluate and compute step (relative to the guess)
      auto eval = open3d::pipelines::registration::EvaluateRegistration(
          *source, *target, voxelsize_fine_ * 4.0, result.transformation_);

      current_fitness_ = eval.fitness_;
      Eigen::Matrix4d delta_src =
          result.transformation_ * map_T_src_guess.inverse();
      double step_trans = delta_src.block<3, 1>(0, 3).norm();
      double step_rot = rotAngleDeg(delta_src.block<3, 3>(0, 0));

      bool accept = false;
      if (reset_mode_) {
        if (current_fitness_ > threshold_fitness_init_) {
          Eigen::Matrix4d map_T_odom_new =
              result.transformation_ * odom_T_src.inverse();
          {
            std::scoped_lock lk(odom2map_mtx_);
            mat_odom2map_ = map_T_odom_new;
          }
          reset_mode_ = false;
          accept = true;
          RCLCPP_INFO(get_logger(),
                      "Reset committed. fitness=%.3f step=%.3fm %.2f°",
                      current_fitness_, step_trans, step_rot);
        } else {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 1000,
              "Reset pending… fitness=%.3f < init threshold=%.3f",
              current_fitness_, threshold_fitness_init_);
        }
      } else {
        // Normal tracking: candidate new map_T_odom and gate the delta vs
        // current
        Eigen::Matrix4d map_T_odom_candidate =
            result.transformation_ * odom_T_src.inverse();
        Eigen::Matrix4d delta_mapO =
            map_T_odom_candidate * map_T_odom_now.inverse();
        double step_m = delta_mapO.block<3, 1>(0, 3).norm();
        double step_deg = rotAngleDeg(delta_mapO.block<3, 3>(0, 0));

        if (current_fitness_ > threshold_fitness_ && step_m < max_step_m_ &&
            step_deg < max_step_deg_) {
          std::scoped_lock lk(odom2map_mtx_);
          mat_odom2map_ = map_T_odom_candidate;
          accept = true;
        }
      }

      // --- Visualization outputs ---

      // Transformed source in map frame (/scan2map)
      {
        auto source_in_map = *source;
        source_in_map.Transform(result.transformation_);
        sensor_msgs::msg::PointCloud2 pc2_scan2map;
        open3d_conversions::open3dToRos(source_in_map, pc2_scan2map);
        pc2_scan2map.header.frame_id = "map";
        pc2_scan2map.header.stamp = tc.stamp;
        pub_scan2map_->publish(pc2_scan2map);
      }

      // Submap (cropped around the ICP pose) for context
      {
        std::shared_ptr<open3d::geometry::PointCloud> sub(
            new open3d::geometry::PointCloud);
        if (submap_extent_xy_ > 0.0 && submap_extent_z_ > 0.0) {
          Eigen::Vector3d c = result.transformation_.block<3, 1>(0, 3);
          open3d::geometry::AxisAlignedBoundingBox aabb(
              c - Eigen::Vector3d(submap_extent_xy_, submap_extent_xy_,
                                  submap_extent_z_),
              c + Eigen::Vector3d(submap_extent_xy_, submap_extent_xy_,
                                  submap_extent_z_));
          sub = pcd_map_fine_->Crop(aabb);
        } else {
          sub = pcd_map_fine_;
        }
        sensor_msgs::msg::PointCloud2 pc2_sub;
        open3d_conversions::open3dToRos(*sub, pc2_sub);
        pc2_sub.header.frame_id = "map";
        pc2_sub.header.stamp = tc.stamp;
        pub_submap_->publish(pc2_sub);
      }

      loop.sleep();
      (void)accept;
    }
  }

  // ---------- Helpers ----------
  bool getTfTransformToMatrix(const std::string &frame,
                              const std::string &child, Eigen::Matrix4d &out) {
    try {
      auto ts = tf_buffer_->lookupTransform(frame, child, tf2::TimePointZero);
      Eigen::Isometry3d iso = tf2::transformToEigen(ts.transform);
      out = iso.matrix();
      return true;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(get_logger(), "TF lookup %s->%s failed: %s", frame.c_str(),
                   child.c_str(), ex.what());
      return false;
    }
  }

  bool lookupEigenTF(const std::string &parent, const std::string &child,
                     const rclcpp::Time &t, Eigen::Matrix4d &out) {
    try {
      auto ts = tf_buffer_->lookupTransform(parent, child, t,
                                            tf2::durationFromSec(0.05));
      Eigen::Isometry3d iso = tf2::transformToEigen(ts.transform);
      out = iso.matrix();
      return true;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "TF %s->%s @%.3f lookup failed: %s", parent.c_str(),
                           child.c_str(), t.seconds(), ex.what());
      out.setIdentity();
      return false;
    }
  }

private:
  // pubs/subs
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      sub_initialpose_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_baselink2map_,
      pub_baselink2map_kalman_, pub_motionlink2map_, pub_odom2map_,
      pub_odom2map_kalman_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_,
      pub_scan_, pub_scan2map_, pub_submap_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
      pub_localization_pose_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_loc_confidence_,
      pub_loc_delay_ms_;

  // TF
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;

  // params
  std::string path_map_;
  double voxelsize_coarse_{0.2}, voxelsize_fine_{0.05};
  double threshold_fitness_{0.9}, threshold_fitness_init_{0.9};
  int queue_maxsize_{5}, maxpoints_source_{50000}, maxpoints_target_{200000};
  double loc_frequency_s_{2.0};
  double confidence_loc_th_{0.6};
  double dis_updatemap_{5.0};
  bool save_scan_{false};

  // reset / gating
  bool reset_mode_{false};
  int warmup_scans_needed_{0};
  int reset_warmup_scans_param_{3};
  double max_step_m_{0.5};
  double max_step_deg_{5.0};

  // submap viz params
  double submap_extent_xy_{15.0};
  double submap_extent_z_{5.0};

  // state
  Eigen::Matrix4d mat_baselink2odom_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_odom2map_{
      Eigen::Matrix4d::Identity()}; // actually T_map_odom
  Eigen::Matrix4d mat_odom2map_kalman_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_baselink2map_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_initialpose_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_imulink2baselink_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_baselink2motionlink_{Eigen::Matrix4d::Identity()};

  std::shared_ptr<open3d::geometry::PointCloud> pcd_map_ori_, pcd_map_coarse_,
      pcd_map_fine_, pcd_map_cur_, pcd_scan_cur_;
  std::queue<TimedCloud> scan_queue_;
  std::mutex scan_mtx_, odom2map_mtx_, exit_mtx_, ts_mtx_;
  rclcpp::Time last_odom_stamp_;
  bool loc_initialized_{false};
  double current_fitness_{0.0};
  Eigen::Vector3d last_loc_{0, 0, -5000};

  // worker
  std::thread worker_;
  bool exiting_{false};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GlobalLocalizationNode>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
