#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>

#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <open3d/Open3D.h>

#include "open3d_conversions/open3d_conversions.hpp"
#include "open3d_registration/open3d_registration.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

// ---------- Minimal Eigen <-> ROS geometry helpers (no tf2 includes)
// ----------
static inline Eigen::Isometry3d
poseMsgToIsometry(const geometry_msgs::msg::Pose &p) {
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y,
                       p.orientation.z);
  if (q.norm() == 0.0)
    q = Eigen::Quaterniond::Identity();
  else
    q.normalize();
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return T;
}

static inline geometry_msgs::msg::Pose
isometryToPose(const Eigen::Isometry3d &T) {
  geometry_msgs::msg::Pose p;
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  Eigen::Quaterniond q(T.rotation());
  q.normalize();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

static inline geometry_msgs::msg::TransformStamped isometryToTransformStamped(
    const Eigen::Isometry3d &T, const rclcpp::Time &stamp,
    const std::string &frame_id, const std::string &child_frame_id) {
  geometry_msgs::msg::TransformStamped ts;
  ts.header.stamp = stamp;
  ts.header.frame_id = frame_id;
  ts.child_frame_id = child_frame_id;
  ts.transform.translation.x = T.translation().x();
  ts.transform.translation.y = T.translation().y();
  ts.transform.translation.z = T.translation().z();
  Eigen::Quaterniond q(T.rotation());
  q.normalize();
  ts.transform.rotation.x = q.x();
  ts.transform.rotation.y = q.y();
  ts.transform.rotation.z = q.z();
  ts.transform.rotation.w = q.w();
  return ts;
}

// ---------- Simple 1D Kalman filter ----------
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
    const double x_pri = x_, p_pri = p_ + q_;
    const double k = p_pri / (p_pri + r_);
    x_ = x_pri + k * (z - x_pri);
    p_ = (1.0 - k) * p_pri;
  }
  double value() const { return x_; }

private:
  double q_{0.0}, r_{0.0}, x_{0.0}, p_{1.0};
};

class GlobalLocalizationNode : public rclcpp::Node {
public:
  GlobalLocalizationNode() : Node("global_loc_node") {
    // --- Parameters ---
    path_map_ = declare_parameter<std::string>("path_map", "");
    voxelsize_coarse_ = declare_parameter<double>("voxelsize_coarse", 0.2);
    voxelsize_fine_ = declare_parameter<double>("voxelsize_fine", 0.05);
    threshold_fitness_ = declare_parameter<double>("threshold_fitness", 0.9);
    threshold_fitness_init_ =
        declare_parameter<double>("threshold_fitness_init", 0.9);
    queue_maxsize_ = declare_parameter<int>("pcd_queue_maxsize", 5);
    maxpoints_source_ = declare_parameter<int>("maxpoints_source", 50000);
    maxpoints_target_ = declare_parameter<int>("maxpoints_target", 200000);
    loc_frequency_s_ = declare_parameter<double>("loc_frequence", 2.0);
    confidence_loc_th_ = declare_parameter<double>("confidence_loc_th", 0.6);
    dis_updatemap_ = declare_parameter<double>("dis_updatemap", 5.0);
    save_scan_ = declare_parameter<bool>("save_scan", false);

    // Initial pose: [x, y, z, roll, pitch, yaw]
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

    // TF broadcasters only (no listeners/buffers)
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    tf_static_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    // Publishers
    pub_baselink2map_ =
        create_publisher<nav_msgs::msg::Odometry>("/baselink2map", 10);
    pub_baselink2map_kalman_ =
        create_publisher<nav_msgs::msg::Odometry>("/baselink2map_kalman", 10);
    pub_motionlink2map_ =
        create_publisher<nav_msgs::msg::Odometry>("/motion_link/odom", 10);
    pub_odom2map_ = create_publisher<nav_msgs::msg::Odometry>("/odom2map", 10);
    pub_odom2map_kalman_ =
        create_publisher<nav_msgs::msg::Odometry>("/odom2map_kalman", 10);
    pub_map_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map", 1);
    pub_submap_ = create_publisher<sensor_msgs::msg::PointCloud2>("/submap", 1);
    pub_scan2map_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/scan2map", 1);
    pub_scan_ = create_publisher<sensor_msgs::msg::PointCloud2>("/scan", 1);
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

    // Init transforms/state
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

    // Publish coarse map once
    sensor_msgs::msg::PointCloud2 pc2_map;
    open3d_conversions::open3dToRos(*pcd_map_coarse_, pc2_map);
    pc2_map.header.frame_id = "map";
    pc2_map.header.stamp = now();
    pub_map_->publish(pc2_map);

    // Start worker thread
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
    Eigen::Isometry3d iso = poseMsgToIsometry(msg->pose.pose);
    Eigen::Matrix4d mat_imulink2odom = iso.matrix();

    // If you have imu_link->base_link extrinsic, apply it; otherwise identity
    Eigen::Matrix4d mat_imulink2baselink = Eigen::Matrix4d::Identity();
    mat_baselink2odom_ = mat_imulink2odom * mat_imulink2baselink.inverse();

    // baselink->map
    mat_baselink2map_ = mat_odom2map_ * mat_baselink2odom_;

    // Publish baselink->map odom
    nav_msgs::msg::Odometry bl2map;
    {
      Eigen::Isometry3d iso_bl2map = Eigen::Isometry3d::Identity();
      iso_bl2map.matrix() = mat_baselink2map_;
      bl2map.pose.pose = isometryToPose(iso_bl2map);
      bl2map.header.frame_id = "map";
      bl2map.child_frame_id = "base_link";
      bl2map.header.stamp = msg->header.stamp;
      pub_baselink2map_->publish(bl2map);
    }

    // Publish odom->map odom
    nav_msgs::msg::Odometry odom2map;
    {
      Eigen::Isometry3d iso_o2m = Eigen::Isometry3d::Identity();
      iso_o2m.matrix() = mat_odom2map_;
      odom2map.pose.pose = isometryToPose(iso_o2m);
      odom2map.header.frame_id = "map";
      odom2map.child_frame_id = "odom";
      odom2map.header.stamp = msg->header.stamp;
      pub_odom2map_->publish(odom2map);

      // Broadcast TF map->odom
      geometry_msgs::msg::TransformStamped ts =
          isometryToTransformStamped(iso_o2m, msg->header.stamp, "map", "odom");
      tf_broadcaster_->sendTransform(ts);
    }

    // Confidence + latency (filled by localization loop)
    if (loc_initialized_) {
      std_msgs::msg::Float32 conf;
      conf.data = current_fitness_;
      pub_loc_confidence_->publish(conf);
      std_msgs::msg::Float32 delay;
      delay.data = (now() - msg->header.stamp).seconds() * 1000.0f;
      pub_loc_delay_ms_->publish(delay);

      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = msg->header.stamp;
      Eigen::Isometry3d iso_bl2map = Eigen::Isometry3d::Identity();
      iso_bl2map.matrix() = mat_baselink2map_;
      pose.pose = isometryToPose(iso_bl2map);
      pub_localization_pose_->publish(pose);
    }
  }

  void scanCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    open3d::geometry::PointCloud pcd;
    open3d_conversions::rosToOpen3d(msg, pcd);

    std::scoped_lock lk(scan_mtx_);
    if (scan_queue_.size() >= static_cast<size_t>(queue_maxsize_)) {
      scan_queue_.pop();
    }
    scan_queue_.push(std::move(pcd));
  }

  void initialPoseCb(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    Eigen::Isometry3d iso = poseMsgToIsometry(msg->pose.pose);
    std::scoped_lock lk(odom2map_mtx_);
    mat_initialpose_ = iso.matrix();
    mat_odom2map_ = mat_initialpose_;
    RCLCPP_INFO(get_logger(), "Initial pose set.");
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

    // Precompute fine map normals already done in ctor
    loc_initialized_ = true;

    // Main loop: naive ICP refinement
    rclcpp::Rate loop(1.0 / std::max(0.1, loc_frequency_s_));
    while (rclcpp::ok()) {
      auto tic = now();

      std::shared_ptr<open3d::geometry::PointCloud> source(
          new open3d::geometry::PointCloud);
      {
        std::scoped_lock lk(scan_mtx_);
        if (!scan_queue_.empty()) {
          *source = scan_queue_.back(); // use latest accumulated
        } else {
          loop.sleep();
          continue;
        }
      }

      // Target: current (fine) map (could crop a submap around current pose)
      std::shared_ptr<open3d::geometry::PointCloud> target(
          new open3d::geometry::PointCloud);
      {
        std::scoped_lock lk(odom2map_mtx_);
        *target = *pcd_map_fine_;
      }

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

      Eigen::Matrix4d reg_guess;
      {
        std::scoped_lock lk(odom2map_mtx_);
        reg_guess = mat_odom2map_;
      }

      // ICP
      auto result = pcd_tools::RegistrationIcp(
          source, target, voxelsize_fine_ * 2.0, reg_guess,
          /*point-to-plane*/ 1, /*iters*/ 30);

      // Evaluate and update
      auto eval = open3d::pipelines::registration::EvaluateRegistration(
          *source, *target, voxelsize_fine_ * 4.0, result.transformation_);

      current_fitness_ = eval.fitness_;
      if (current_fitness_ > threshold_fitness_) {
        std::scoped_lock lk(odom2map_mtx_);
        mat_odom2map_ = result.transformation_;
      }

      auto toc = now();
      (void)tic;
      (void)toc;
      loop.sleep();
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

  // tf (broadcasters only)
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

  // state
  Eigen::Matrix4d mat_baselink2odom_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_odom2map_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_odom2map_kalman_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_baselink2map_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_initialpose_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_imulink2baselink_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d mat_baselink2motionlink_{Eigen::Matrix4d::Identity()};

  std::shared_ptr<open3d::geometry::PointCloud> pcd_map_ori_, pcd_map_coarse_,
      pcd_map_fine_, pcd_map_cur_, pcd_scan_cur_;
  std::queue<open3d::geometry::PointCloud> scan_queue_;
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
