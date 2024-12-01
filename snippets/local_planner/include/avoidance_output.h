#pragma once

#include <chrono>
#include <Eigen/Dense>
#include <vector>

namespace avoidance {

// Enum for waypoint choices
enum waypoint_choice { hover, tryPath, direct, reachHeight };

// Struct to hold avoidance output data
struct avoidanceOutput {
  float cruise_velocity;     // mission cruise velocity
  std::chrono::steady_clock::time_point last_path_time;  // Finish build time for the VFH+* tree

  std::vector<Eigen::Vector3f> path_node_positions;  // Array of tree nodes
                                                     // position, each node
                                                     // is the minimum cost
                                                     // node for each tree
                                                     // depth level
};
}
