#include "../include/local_planner_v1.h"

#include "../include/common.h"
#include "../include/star_planner.h"
#include "../include/tree_node.h"
#include <chrono>
#include <iostream>


#ifdef Verbose_debug
#include <sstream>
#define DEBUG_PRINT(x)                                      \
    do {                                                   \
        std::stringstream ss;                              \
        ss << x;                                           \
        std::cout << ss.str() << std::endl;                \
    } while (0)
#else
#define DEBUG_PRINT(x)
#endif

std::stringstream debug_stream;




namespace avoidance {

LocalPlanner::LocalPlanner() : star_planner_(new StarPlanner()) {}

LocalPlanner::~LocalPlanner() {}

// update UAV pose
void LocalPlanner::setState(const Eigen::Vector3f& pos, const Eigen::Vector3f& vel, const Eigen::Quaternionf& q) {
  position_ = pos;
  velocity_ = vel;
  yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
  pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
  star_planner_->setPose(position_, velocity_);
}

// set parameters changed by dynamic rconfigure
void LocalPlanner::dynamicReconfigureSetParams() {
    max_sensor_range_ = config_.max_sensor_range_;
    cost_params_.pitch_cost_param = config_.pitch_cost_param_;
    cost_params_.yaw_cost_param = config_.yaw_cost_param_;
    cost_params_.velocity_cost_param = config_.velocity_cost_param_;
    cost_params_.obstacle_cost_param = config_.obstacle_cost_param_;
    max_point_age_s_ = config_.max_point_age_s_;
    min_num_points_per_cell_ = config_.min_num_points_per_cell_;
    min_sensor_range_ = config_.min_sensor_range_;
    timeout_startup_ = config_.timeout_startup_;
    timeout_critical_ = config_.timeout_critical_;
    timeout_termination_ = config_.timeout_termination_;
    children_per_node_ = config_.children_per_node_;
    n_expanded_nodes_ = config_.n_expanded_nodes_;
    smoothing_margin_degrees_ = config_.smoothing_margin_degrees_;

    if (getGoal().z() != config_.goal_z_param) {
        auto goal = getGoal();
        goal.z() = config_.goal_z_param;
        setGoal(goal);
    }

    // Pass the `config_` directly
    star_planner_->dynamicReconfigureSetStarParams(config_);

    DEBUG_PRINT("\033[0;35m[OA] Dynamic reconfigure call \033[0m");

}


// void LocalPlanner::setPointcloud(const pcl::PointCloud<pcl::PointXYZI>& cloud) { original_cloud_vector_ = cloud; }



void LocalPlanner::setGoal(const Eigen::Vector3f& goal) {
  goal_ = goal;

  std::cout << "===== Set Goal ======: [" 
          << goal_.x() << ", " 
          << goal_.y() << ", " 
          << goal_.z() << "]." 
          << std::endl;
  applyGoal();
}
void LocalPlanner::setPreviousGoal(const Eigen::Vector3f& prev_goal) { prev_goal_ = prev_goal; }

void LocalPlanner::setFOV(int i, const FOV& fov) {
  if (i < fov_fcu_frame_.size()) {
    fov_fcu_frame_[i] = fov;
  } else {
    fov_fcu_frame_.push_back(fov);
  }
}

Eigen::Vector3f LocalPlanner::getGoal() const { return goal_; }

void LocalPlanner::applyGoal() { star_planner_->setGoal(goal_); }

void LocalPlanner::runPlanner() {
  debug_stream << "\033[1;35m[OA] Planning started, using "
             << static_cast<int>(original_cloud_vector_.size()) 
             << " cameras\n \033[0m";
  DEBUG_PRINT(debug_stream.str());


  auto now = std::chrono::steady_clock::now();
  float elapsed_since_last_processing = std::chrono::duration_cast<std::chrono::duration<float>>(now - last_pointcloud_process_time_).count();
  // Print all arguments
  
  debug_stream << "\033[1;34m[OA] processPointcloud Arguments:\n"
             << "  final_cloud_: [size = " << final_cloud_.size() << "]\n"
             << "  original_cloud_vector_: [size = " << original_cloud_vector_.size() << "]\n"
             << "  fov_fcu_frame_: [size = " << fov_fcu_frame_.size() << "]\n"
             << "  yaw_fcu_frame_deg_: " << yaw_fcu_frame_deg_ << "\n"
             << "  pitch_fcu_frame_deg_: " << pitch_fcu_frame_deg_ << "\n"
             << "  position_: [x = " << position_.x() 
             << ", y = " << position_.y() 
             << ", z = " << position_.z() << "]\n"
             << "  min_sensor_range_: " << min_sensor_range_ << "\n"
             << "  max_sensor_range_: " << max_sensor_range_ << "\n"
             << "  max_point_age_s_: " << max_point_age_s_ << "\n"
             << "  elapsed_since_last_processing: " << elapsed_since_last_processing << "\n"
             << "  min_num_points_per_cell_: " << min_num_points_per_cell_ << "\n"
             << "  final_cloud.header.frame_id: " << final_cloud_.header.frame_id << "\n"
             << "\033[0m";

  DEBUG_PRINT(debug_stream.str());

  processPointcloud(final_cloud_, original_cloud_vector_, fov_fcu_frame_, yaw_fcu_frame_deg_, pitch_fcu_frame_deg_,
                    position_, min_sensor_range_, max_sensor_range_, max_point_age_s_, elapsed_since_last_processing,
                    min_num_points_per_cell_);
  debug_stream << "\033[1;34m[OA] After processPointcloud Arguments:\n"
             << "  final_cloud_: [size = " << final_cloud_.size() << "]\n"
             << "  original_cloud_vector_: [size = " << original_cloud_vector_.size() << "]\n"
             << "  fov_fcu_frame_: [size = " << fov_fcu_frame_.size() << "]\n"
             << "  yaw_fcu_frame_deg_: " << yaw_fcu_frame_deg_ << "\n"
             << "  pitch_fcu_frame_deg_: " << pitch_fcu_frame_deg_ << "\n"
             << "  position_: [x = " << position_.x() 
             << ", y = " << position_.y() 
             << ", z = " << position_.z() << "]\n"
             << "  min_sensor_range_: " << min_sensor_range_ << "\n"
             << "  max_sensor_range_: " << max_sensor_range_ << "\n"
             << "  max_point_age_s_: " << max_point_age_s_ << "\n"
             << "  elapsed_since_last_processing: " << elapsed_since_last_processing << "\n"
             << "  min_num_points_per_cell_: " << min_num_points_per_cell_ << "\n"
             << "  final_cloud.header.frame_id: " << final_cloud_.header.frame_id << "\n"
             << "\033[0m";

  DEBUG_PRINT(debug_stream.str());


last_pointcloud_process_time_ = std::chrono::steady_clock::now();

  determineStrategy();
}

void LocalPlanner::create2DObstacleRepresentation(const bool send_to_fcu) {
  // construct histogram if it is needed
  // or if it is required by the FCU
  Histogram new_histogram = Histogram(ALPHA_RES);
  to_fcu_histogram_.setZero();
  generateNewHistogram(new_histogram, final_cloud_, position_);

  if (send_to_fcu) {
    compressHistogramElevation(to_fcu_histogram_, new_histogram, position_);
  }
  polar_histogram_ = new_histogram;

  // generate histogram image for logging
  generateHistogramImage(polar_histogram_);
}

void LocalPlanner::generateHistogramImage(Histogram& histogram) {
  histogram_image_data_.clear();
  histogram_image_data_.reserve(GRID_LENGTH_E * GRID_LENGTH_Z);

  // fill image data
  for (int e = GRID_LENGTH_E - 1; e >= 0; e--) {
    for (int z = 0; z < GRID_LENGTH_Z; z++) {
      float dist = histogram.get_dist(e, z);
      float depth_val = dist > 0.01f ? 255.f - 255.f * dist / max_sensor_range_ : 0.f;
      histogram_image_data_.push_back((int)std::max(0.0f, std::min(255.f, depth_val)));
    }
  }
}

void LocalPlanner::determineStrategy() {
  // clear cost image
  cost_image_data_.clear();
  cost_image_data_.resize(3 * GRID_LENGTH_E * GRID_LENGTH_Z, 0);

  create2DObstacleRepresentation(px4_.param_cp_dist > 0.f);

  // calculate the vehicle projected position on the line between the previous and current goal
  Eigen::Vector2f u_prev_to_goal = (goal_ - prev_goal_).head<2>().normalized();
  Eigen::Vector2f prev_to_pos = (position_ - prev_goal_).head<2>();
  closest_pt_.head<2>() = prev_goal_.head<2>() + (u_prev_to_goal * u_prev_to_goal.dot(prev_to_pos));
  closest_pt_.z() = goal_.z();

  // if the vehicle is less than the cruise speed away from the line or if prev goal is the same as goal,
  // set the projection point to the goal such that the cost function doesn't pull the vehicle towards the line
  if ((position_ - closest_pt_).head<2>().norm() < px4_.param_mpc_xy_cruise ||
      (goal_ - prev_goal_).head<2>().norm() < 0.001f) {
    closest_pt_ = goal_;
  }

  if (!polar_histogram_.isEmpty()) {
    getCostMatrix(polar_histogram_, goal_, position_, velocity_, cost_params_, smoothing_margin_degrees_, closest_pt_,
                  max_sensor_range_, min_sensor_range_, cost_matrix_, cost_image_data_);

    star_planner_->setParams(cost_params_);
    star_planner_->setPointcloud(final_cloud_);
    star_planner_->setClosestPointOnLine(closest_pt_);

    // build search tree
    star_planner_->buildLookAheadTree();
    last_path_time_ = std::chrono::steady_clock::now();
  }
}




Eigen::Vector3f LocalPlanner::getPosition() const { return position_; }

const pcl::PointCloud<pcl::PointXYZI>& LocalPlanner::getPointcloud() const { return final_cloud_; }

void LocalPlanner::setDefaultPx4Parameters() {
  px4_.param_mpc_auto_mode = 1;
  px4_.param_mpc_jerk_min = 8.f;
  px4_.param_mpc_jerk_max = 20.f;
  px4_.param_mpc_acc_up_max = 10.f;
  px4_.param_mpc_z_vel_max_up = 3.f;
  px4_.param_mpc_acc_down_max = 10.f;
  px4_.param_mpc_z_vel_max_dn = 1.f;
  px4_.param_mpc_acc_hor = 5.f;
  px4_.param_mpc_xy_cruise = 3.f;
  px4_.param_mpc_tko_speed = 1.f;
  px4_.param_mpc_land_speed = 0.7f;
  px4_.param_cp_dist = 4.f;
}

void LocalPlanner::getTree(std::vector<TreeNode>& tree, std::vector<int>& closed_set,
                           std::vector<Eigen::Vector3f>& path_node_positions) const {
  tree = star_planner_->tree_;
  closed_set = star_planner_->closed_set_;
  path_node_positions = star_planner_->path_node_positions_;
}


avoidanceOutput LocalPlanner::getAvoidanceOutput() const {
  avoidanceOutput out;

  // calculate maximum speed given the sensor range and vehicle parameters
  // quadratic solve of 0 = u^2 + 2as, with s = u * |a/j| + r
  // u = initial velocity, a = max acceleration
  // s = stopping distance under constant acceleration
  // j = maximum jerk, r = maximum range sensor distance
  float accel_ramp_time = px4_.param_mpc_acc_hor / px4_.param_mpc_jerk_max;
  float a = 1;
  float b = 2 * px4_.param_mpc_acc_hor * accel_ramp_time;
  float c = 2 * -px4_.param_mpc_acc_hor * max_sensor_range_;
  float limited_speed = (-b + std::sqrt(b * b - 4 * a * c)) / (2 * a);

  float speed = std::isfinite(mission_item_speed_) ? mission_item_speed_ : px4_.param_mpc_xy_cruise;
  float max_speed = std::min(speed, limited_speed);

  out.cruise_velocity = max_speed;
  out.last_path_time = last_path_time_;

  out.path_node_positions = star_planner_->path_node_positions_;
  return out;
}
}



