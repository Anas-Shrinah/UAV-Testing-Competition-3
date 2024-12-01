#pragma once
struct Config {
    float max_sensor_range_ = 15.0;               // Data points farther away will be discarded
    float min_sensor_range_ = 0.2;                // Discard points closer than this distance
    float pitch_cost_param_ = 25.0;               // Cost function weight for goal-oriented behavior
    float yaw_cost_param_ = 3.0;                  // Cost function weight for maintaining constant heading
    float velocity_cost_param_ = 6000.0;          // Cost function weight for path smoothness
    float obstacle_cost_param_ = 8.5;             // Approximate distance from obstacles (m) when the obstacle distance term dominates the cost function
    float tree_heuristic_weight_ = 35.0;          // Weight for the tree heuristic cost
    float goal_z_param = 3.5;                     // Height of the goal position
    float timeout_startup_ = 5.0;                 // After this timeout, the companion status is MAV_STATE_CRITICAL
    float timeout_critical_ = 0.5;                // After this timeout, the companion status is MAV_STATE_CRITICAL
    float timeout_termination_ = 15.0;            // After this timeout, the companion status is MAV_STATE_FLIGHT_TERMINATION
    float max_point_age_s_ = 20.0;                // Maximum age of a remembered data point
    int min_num_points_per_cell_ = 1;             // Minimum number of points in one area to be kept; points below this are discarded as noise
    float smoothing_speed_xy_ = 10.0;             // Response speed of the smoothing system in XY (set to 0 to disable)
    float smoothing_speed_z_ = 3.0;               // Response speed of the smoothing system in Z (set to 0 to disable)
    float smoothing_margin_degrees_ = 40.0;       // Smoothing radius for obstacle cost in cost histogram

    // Star planner parameters
    int children_per_node_ = 8;                   // Branching factor of the search tree
    int n_expanded_nodes_ = 40;                   // Number of nodes expanded in the complete tree
    float tree_node_distance_ = 2.0;              // Distance between nodes
};
