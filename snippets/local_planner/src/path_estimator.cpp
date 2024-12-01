#include <iostream>
#include <string>
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <thread>       
// #include <pcl_ros/transforms.h>
#include "../include/local_planner_v1.h"
#include "../include/common.h"


#include <boost/python.hpp>
#include <iostream>
#include <vector>

#include <Eigen/StdVector>  // Include this for Eigen aligned allocator


#include <cmath>
// #include <tf/transform_datatypes.h>
#include <random>  

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>





#include "../include/matplotlibcpp.h"
namespace plt = matplotlibcpp;


#define normXY() topRows<2>().norm()

// #ifdef Verbose_debug
// #define DEBUG_PRINT(x) DEBUG_PRINT( x )
// #else
// #define DEBUG_PRINT(x)
// #endif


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




using namespace avoidance;
using namespace boost::python;

// #define M_PI_F 3.14159265358979323846f

// const float DEG_TO_RAD = M_PI_F / 180.f;

// ros::Time cloud_creating_time;
std::chrono::steady_clock::time_point cloud_creating_time;

// pcl::PointCloud<pcl::PointXYZ> cloud;


struct EstimatedPath{
float closestXForYin_;
float closestXForYout_;
std::vector<Eigen::Vector3f>  all_path_nodes_;
};



struct Obstacle {
    float length;
    float width;
    float x;
    float y;
    float rotation;
};


// Global Python objects for module and function
object py_module;
object generate_point_cloud_function;



// // Function to plot the path stored in all_path_nodes
// void plotPath(const std::vector<Eigen::Vector3f>& all_path_nodes) {
//     // Create vectors to store x and y values
//     std::vector<double> x_values;
//     std::vector<double> y_values;

//     // Extract x and y values from all_path_nodes (ignore z axis)
//     for (const auto& node_position : all_path_nodes) {
//         x_values.push_back(static_cast<double>(node_position.x()));
//         y_values.push_back(static_cast<double>(node_position.y()));
//     }

//     // Plot the path using matplotlib-cpp
//     plt::figure_size(800, 600);
//     plt::plot(x_values, y_values, "b-"); // "b-" for blue line
//     plt::title("Path Visualization");
//     plt::xlabel("X Axis");
//     plt::ylabel("Y Axis");
//     plt::grid(true);
//     plt::axis("equal");  // Ensure x and y ticks are the same size

//     // Save the plot to a file
//     // plt::save("path_plot.png");

//     // Show the plot
//     plt::show();
// }


// void plotPathAndObstacles(const std::vector<Eigen::Vector3f>& all_path_nodes, const std::pair<Obstacle, Obstacle>& obstacles) {
//     // Create vectors to store x and y values for the path
//     std::vector<double> x_values;
//     std::vector<double> y_values;

//     // Extract x and y values from all_path_nodes (ignore z axis)
//     for (const auto& node_position : all_path_nodes) {
//         x_values.push_back(static_cast<double>(node_position.x()));
//         y_values.push_back(static_cast<double>(node_position.y()));
//     }

//     // Plot the path using matplotlib-cpp
//     plt::figure_size(800, 600);
//     plt::plot(x_values, y_values, "b-"); // "b-" for blue line
//     plt::title("Path and Obstacles Visualization");
//     plt::xlabel("X Axis");
//     plt::ylabel("Y Axis");
//     plt::grid(true);
//     plt::axis("equal");  // Ensure x and y ticks are the same size

//     // Extract obstacles
//     const Obstacle& obstacle_r = obstacles.first;
//     const Obstacle& obstacle_l = obstacles.second;

//     // Calculate the corners of each obstacle
//     std::vector<double> x_r_corners, y_r_corners;
//     std::vector<double> x_l_corners, y_l_corners;

//     // Right obstacle corners calculation
//     for (int i = 0; i < 4; ++i) {
//         double angle = obstacle_r.rotation + i * 90.0;
//         double rad = angle * M_PI / 180.0;
//         double dx = (i % 2 == 0 ? obstacle_r.length : obstacle_r.width) / 2.0;
//         double dy = (i % 2 == 0 ? obstacle_r.width : obstacle_r.length) / 2.0;
//         double corner_x = obstacle_r.x + dx * std::cos(rad) - dy * std::sin(rad);
//         double corner_y = obstacle_r.y + dx * std::sin(rad) + dy * std::cos(rad);
//         x_r_corners.push_back(corner_x);
//         y_r_corners.push_back(corner_y);
//     }
//     x_r_corners.push_back(x_r_corners[0]);  // Close the rectangle
//     y_r_corners.push_back(y_r_corners[0]);

//     // Left obstacle corners calculation
//     for (int i = 0; i < 4; ++i) {
//         double angle = obstacle_l.rotation + i * 90.0;
//         double rad = angle * M_PI / 180.0;
//         double dx = (i % 2 == 0 ? obstacle_l.length : obstacle_l.width) / 2.0;
//         double dy = (i % 2 == 0 ? obstacle_l.width : obstacle_l.length) / 2.0;
//         double corner_x = obstacle_l.x + dx * std::cos(rad) - dy * std::sin(rad);
//         double corner_y = obstacle_l.y + dx * std::sin(rad) + dy * std::cos(rad);
//         x_l_corners.push_back(corner_x);
//         y_l_corners.push_back(corner_y);
//     }
//     x_l_corners.push_back(x_l_corners[0]);  // Close the rectangle
//     y_l_corners.push_back(y_l_corners[0]);

//     // Plotting obstacles using matplotlib-cpp
//     plt::plot(x_r_corners, y_r_corners, "r-");  // Plot right obstacle in red
//     plt::plot(x_l_corners, y_l_corners, "g-");  // Plot left obstacle in green

//     // Show the plot
//     // plt::show();
// }



void plotPathAndObstacles(const std::vector<Eigen::Vector3f>& all_path_nodes, const std::pair<Obstacle, Obstacle>& obstacles, const std::pair<float, float>& closestXValues) {
    // Create vectors to store x and y values for the path
    std::vector<double> x_values;
    std::vector<double> y_values;

    // Extract x and y values from all_path_nodes (ignore z axis)
    for (const auto& node_position : all_path_nodes) {
        x_values.push_back(static_cast<double>(node_position.x()));
        y_values.push_back(static_cast<double>(node_position.y()));
    }

    // Plot the path using matplotlib-cpp
    plt::figure_size(800, 600);
    plt::plot(x_values, y_values, "b-"); // "b-" for blue line
    plt::title("Path and Obstacles Visualization");
    plt::xlabel("X Axis");
    plt::ylabel("Y Axis");
    plt::grid(true);
    plt::axis("equal");  // Ensure x and y ticks are the same size

    // Extract obstacles
    const Obstacle& obstacle_r = obstacles.first;
    const Obstacle& obstacle_l = obstacles.second;

    // Calculate the corners of each obstacle
    std::vector<double> x_r_corners, y_r_corners;
    std::vector<double> x_l_corners, y_l_corners;

    // Right obstacle corners calculation
    for (int i = 0; i < 4; ++i) {
        double angle = obstacle_r.rotation + i * 90.0;
        double rad = angle * M_PI / 180.0;
        double dx = (i % 2 == 0 ? obstacle_r.length : obstacle_r.width) / 2.0;
        double dy = (i % 2 == 0 ? obstacle_r.width : obstacle_r.length) / 2.0;
        double corner_x = obstacle_r.x + dx * std::cos(rad) - dy * std::sin(rad);
        double corner_y = obstacle_r.y + dx * std::sin(rad) + dy * std::cos(rad);
        x_r_corners.push_back(corner_x);
        y_r_corners.push_back(corner_y);
    }
    x_r_corners.push_back(x_r_corners[0]);  // Close the rectangle
    y_r_corners.push_back(y_r_corners[0]);

    // Left obstacle corners calculation
    for (int i = 0; i < 4; ++i) {
        double angle = obstacle_l.rotation + i * 90.0;
        double rad = angle * M_PI / 180.0;
        double dx = (i % 2 == 0 ? obstacle_l.length : obstacle_l.width) / 2.0;
        double dy = (i % 2 == 0 ? obstacle_l.width : obstacle_l.length) / 2.0;
        double corner_x = obstacle_l.x + dx * std::cos(rad) - dy * std::sin(rad);
        double corner_y = obstacle_l.y + dx * std::sin(rad) + dy * std::cos(rad);
        x_l_corners.push_back(corner_x);
        y_l_corners.push_back(corner_y);
    }
    x_l_corners.push_back(x_l_corners[0]);  // Close the rectangle
    y_l_corners.push_back(y_l_corners[0]);

    // Plotting obstacles using matplotlib-cpp
    plt::plot(x_r_corners, y_r_corners, "r-");  // Plot right obstacle in red
    plt::plot(x_l_corners, y_l_corners, "g-");  // Plot left obstacle in green

    // Generate file name for the plot using the same logic as before
    std::ostringstream fileNameStream;
    fileNameStream << std::fixed << std::setprecision(0)
                   << closestXValues.first << "-" << closestXValues.second << "-"
                   << obstacle_r.length << "x" << obstacle_r.width << "-"
                   << obstacle_r.x << "x" << obstacle_r.y << "-"
                   << obstacle_l.length << "x" << obstacle_l.width << "-"
                   << obstacle_l.x << "x" << obstacle_l.y << "-path_nodes_plot.png";
    std::string fileName = fileNameStream.str();

    // Save the plot
    std::string directory = "result/";
    std::string fullPath = directory + fileName;
    plt::save(fullPath);

    // Inform the user that the plot has been saved successfully
    DEBUG_PRINT( "Plot has been saved to " + fileName );
}



void initializePython() {
    // Initialize the Python interpreter
    Py_Initialize();

    // Add the current directory to sys.path
    object sys = import("sys");
    sys.attr("path").attr("append")(".");

    // Import the Python module
    py_module = import("point_cloud_generator");

    // Get the function from the module
    generate_point_cloud_function = py_module.attr("generate_point_cloud");
}


pcl::PointCloud<pcl::PointXYZ> generatePointCloudFromPython(const Eigen::Vector3f& pos, const Eigen::Vector3f& centre, const Obstacle& obstacle_r, const Obstacle& obstacle_l) {


      pcl::PointCloud<pcl::PointXYZ> cloud; // Declare the cloud variable here to make it accessible after Python processing
    try {
        
        // // Pass camera position and centre as arguments using a tuple
        // object args = make_tuple(pos.x(), pos.z(), pos.y(), centre.x(), centre.z(), centre.y());

        // // Pass camera position, centre, and obstacles as arguments using a tuple
        // object args = make_tuple(
        //     pos.x(), pos.z(), pos.y(),           // Camera position (x, z, y)
        //     centre.x(), centre.z(), centre.y(),  // centre point (x, z, y)
            
        //     // Obstacle 1 properties
        //     obstacle_r.length, 
        //     obstacle_r.width, 
        //     obstacle_r.x, 
        //     obstacle_r.y, 
        //     obstacle_r.rotation,

        //     // Obstacle 2 properties
        //     obstacle_l.length, 
        //     obstacle_l.width, 
        //     obstacle_l.x, 
        //     obstacle_l.y, 
        //     obstacle_l.rotation
        // );

          // Pass obstacles as dictionaries to reduce number of arguments
        dict obstacle_r_dict;
        obstacle_r_dict["length"] = obstacle_r.length;
        obstacle_r_dict["width"] = obstacle_r.width;
        obstacle_r_dict["x"] = obstacle_r.x;
        obstacle_r_dict["y"] = obstacle_r.y;
        obstacle_r_dict["rotation"] = obstacle_r.rotation;

        dict obstacle_l_dict;
        obstacle_l_dict["length"] = obstacle_l.length;
        obstacle_l_dict["width"] = obstacle_l.width;
        obstacle_l_dict["x"] = obstacle_l.x;
        obstacle_l_dict["y"] = obstacle_l.y;
        obstacle_l_dict["rotation"] = obstacle_l.rotation;

        object args = make_tuple(
            pos.x(), pos.z(), pos.y(),           // Camera position (x, z, y)
            centre.x(), centre.z(), centre.y(),  // centre point (x, z, y)
            obstacle_r_dict,  // Pass Obstacle 1 as a Python dictionary
            obstacle_l_dict   // Pass Obstacle 2 as a Python dictionary
        );

         

        DEBUG_PRINT( "Calling Python function..." );
        // Call the function to get the point cloud JSON
        object result = generate_point_cloud_function(*args);
        DEBUG_PRINT( "Python function completed." );
      

        // Set the header information
        auto timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(cloud_creating_time.time_since_epoch()).count();
        cloud.header.stamp = static_cast<uint64_t>(timestamp_ms);

        cloud_creating_time += std::chrono::milliseconds(100);
        // cloud.header.stamp = pcl_conversions::toPCL(ros::Time::now());  // Convert ROS time to PCL-compatible timestamp
        cloud.header.frame_id = "camera_link";  // Set the frame ID

        // Assume the result is a list of dictionaries
        for (int i = 0; i < len(result); ++i) {
            dict point_dict = extract<dict>(result[i]);
            pcl::PointXYZ point;
            point.x = extract<float>(point_dict["z"]);
            point.y = -1 *extract<float>(point_dict["x"]);
            point.z = -1 *extract<float>(point_dict["y"]);
            cloud.push_back(point);
        }

        // for (const auto& point : cloud.points) {
        // DEBUG_PRINT( "Point: (" point.x << ", " << point.y << ", " << point.z << ")" );
        // }

        // Print size of the point cloud
        DEBUG_PRINT( "Point cloud size: " << cloud.size() );
        DEBUG_PRINT( "&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&77: " );


    } catch (error_already_set) {
        PyErr_Print();
    }

    
    return cloud;
}

// Function to calculate the quaternion that represents the orientation towards a target point
Eigen::Quaternionf calculateQuaternionLookAt(const Eigen::Vector3f& eye, const Eigen::Vector3f& centre) {
    // Calculate the direction vector from `eye` to `centre`
    Eigen::Vector3f direction = centre - eye;
    direction.normalize();  // Normalize to get a unit vector

    // Define the default forward direction in the world frame (assumed to be +X)
    Eigen::Vector3f defaultForward(1.0f, 0.0f, 0.0f);

    // Calculate the rotation axis using the cross product
    Eigen::Vector3f rotationAxis = defaultForward.cross(direction);
    float rotationAxisNorm = rotationAxis.norm();

    // Handle the case where vectors are parallel or anti-parallel
    if (rotationAxisNorm < 1e-6) {
        // If the direction is parallel to the default forward vector
        if (defaultForward.dot(direction) > 0) {
            // No rotation needed
            return Eigen::Quaternionf(1.0f, 0.0f, 0.0f, 0.0f);
        } else {
            // Vectors are anti-parallel, 180-degree rotation around any axis orthogonal to defaultForward
            return Eigen::Quaternionf(0.0f, 0.0f, 1.0f, 0.0f);  // Rotate 180 degrees around Z-axis
        }
    }

    // Normalize the rotation axis
    rotationAxis.normalize();

    // Calculate the angle between the forward direction and the target direction
    float dotProduct = defaultForward.dot(direction);
    // float rotationAngle = std::acos(std::clamp(dotProduct, -1.0f, 1.0f));  // Clamp to prevent numerical issues
    float clampedDotProduct = std::max(-1.0f, std::min(1.0f, dotProduct));
    float rotationAngle = std::acos(clampedDotProduct);

    // Calculate the quaternion components
    float w = std::cos(rotationAngle / 2.0f);
    float x = rotationAxis.x() * std::sin(rotationAngle / 2.0f);
    float y = rotationAxis.y() * std::sin(rotationAngle / 2.0f);
    float z = rotationAxis.z() * std::sin(rotationAngle / 2.0f);

    return Eigen::Quaternionf(w, x, y, z);
}



// Eigen::Vector3f calculateLookAtPoint(const Eigen::Vector3f& goto_position ,const Eigen::Quaternionf& orientation, float distance) {
//     // Define the unit forward vector in local frame (assuming x-axis is forward)
//     Eigen::Vector3f local_forward(1.0f, 0.0f, 0.0f);
    
//     // Rotate the forward vector by the orientation to get the direction in world coordinates
//     Eigen::Vector3f forward_direction = orientation * local_forward;

//     // Scale the direction by the desired distance
//     Eigen::Vector3f scaled_direction = forward_direction.normalized() * distance;

//     // Calculate the new look-at point by adding the scaled direction to the current position
//     Eigen::Vector3f look_at_point = goto_position + scaled_direction;

//     return look_at_point;
// }

Eigen::Vector3f calculateNext(const Eigen::Vector3f& current, const Eigen::Vector3f& end) {
    // Step 1: Calculate the direction vector from `current` to `end`
    Eigen::Vector3f direction = end - current;

    DEBUG_PRINT( "direction:" << direction );

    // Step 2: Calculate the distance between `current` and `end`
    float distance_to_end = direction.norm();

    DEBUG_PRINT( "distance_to_end:" << distance_to_end );

    // Step 3: Determine the step distance (either 1 or the remaining distance to `end`)
    float step_distance = std::min(1.0f, distance_to_end);

    DEBUG_PRINT( "step_distance:" << step_distance );

    // Step 4: Normalize the direction vector
    if (distance_to_end > 0.0f) { // To avoid division by zero
        direction.normalize();
    }

    // Step 5: Calculate the next point
    Eigen::Vector3f next = current + direction * step_distance;
    DEBUG_PRINT( "next:" << next );

    return next;
}

Eigen::Vector3f calculateVelocityVector(const Eigen::Vector3f& current, const Eigen::Vector3f& next) {
    // Step 1: Calculate the direction vector from `current` to `next`
    Eigen::Vector3f direction = next - current;

    // Step 2: Normalize the direction vector to get a unit vector
    float direction_norm = direction.norm();
    Eigen::Vector3f unit_direction(0.0f, 0.0f, 0.0f);  // Default value if current == next

    if (direction_norm > 1e-6) { // Avoid division by zero or extremely small values
        unit_direction = direction / direction_norm;
    }

    // Step 3: Scale the unit direction by the desired speed (1 meter per second)
    float speed = 2.0f; // Speed in meters per second
    Eigen::Vector3f velocity = unit_direction * speed;

    return velocity;
}


// tf::Transform CalculateTransform(const Eigen::Vector3f& pos, const Eigen::Quaternionf& q) {
//     // static tf::TransformBroadcaster br;
//     tf::Transform transform;
//     transform.setOrigin(tf::Vector3( pos.x(),  pos.y(), pos.z()));
//     // transform.setOrigin(tf::Vector3( 0,0,0));
//     tf::Quaternion tf_q(q.x(), q.y(), q.z(), q.w());
//     transform.setRotation(tf_q);
//     // br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "local_origin", "camera_link"));
//     ROS_INFO("Broadcasting transform from local_origin to camera_link at position (%f, %f, %f)", pos.x(), pos.y(), pos.z());
//     return transform;
// }

Eigen::Affine3f CalculateTransform(const Eigen::Vector3f& pos, const Eigen::Quaternionf& q) {
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    transform.translation() = pos;           // Set the translation
    transform.linear() = q.toRotationMatrix();  // Set the rotation from quaternion
    DEBUG_PRINT( "Transform calculated: Translation (" 
              << pos.x() << ", " << pos.y() << ", " << pos.z() << ")" );
    return transform;
}

// Function to find the x-coordinate of the point with y-coordinate closest to the given target y value
std::pair<float, float> findClosestXAtY(const std::vector<Eigen::Vector3f>& points) {
    // Hardcoded target y values
    float targetYin = 10.0f;
    float targetYout = 40.0f;

    // Variables to track the closest points
    float minDifferenceYin = std::numeric_limits<float>::max();
    float minDifferenceYout = std::numeric_limits<float>::max();
    float closestXForYin = 0.0f; // xin
    float closestXForYout = 0.0f; // xout
    float yDifferenceIn;
    float yDifferenceOut;

    // Iterate through all the points to find the closest x-coordinates for y = 10 and y = 40
    for (const auto& point : points) {
        // Calculate difference with y = 10
        yDifferenceIn = std::abs(point.y() - targetYin);
        if (yDifferenceIn < minDifferenceYin) {
            minDifferenceYin = yDifferenceIn;
            closestXForYin = point.x(); // Update xin
        }

        // Calculate difference with y = 40
        yDifferenceOut = std::abs(point.y() - targetYout);
        if (yDifferenceOut < minDifferenceYout) {
            minDifferenceYout = yDifferenceOut;
            closestXForYout = point.x(); // Update xout
        }
    }

    // Print the results
    DEBUG_PRINT( "X-coordinate (xin) closest to y = " << targetYin << ": " << closestXForYin );
    DEBUG_PRINT( "X-coordinate (xout) closest to y = " << targetYout << ": " << closestXForYout );

    // Return the pair of closest x-coordinates
    return std::make_pair(closestXForYin, closestXForYout);
}

// void writePathNodes(const std::vector<Eigen::Vector3f>& points) {

// // Open an output file stream for writing the CSV file
//     std::ofstream file("path_nodes.csv");
//     if (!file.is_open()) {
//         std::cerr << "Error opening file for writing!" );
        
//     }

//     // Write the header row
//     file << "X,Y,Z\n";

//     // Write each path node to the CSV file
//     for (const auto& node_position : points) {
//         file << node_position.x() << "," << node_position.y() << "," << node_position.z() );
//     }

//     // Close the file stream
//     file.close();

//     // Inform the user that the file has been written successfully
//     DEBUG_PRINT( "Path nodes have been written to path_nodes.csv" );
// }


void writePathNodes(const std::vector<Eigen::Vector3f>& points, const std::pair<float, float>& closestXValues, const std::pair<Obstacle, Obstacle>& obstacles) {
    // Extract obstacle details
    const Obstacle& obstacle_r = obstacles.first;
    const Obstacle& obstacle_l = obstacles.second;

    // Generate file name using closestXValues and obstacle details without decimal points
    std::ostringstream fileNameStream;
    fileNameStream << std::fixed << std::setprecision(0)
                   << closestXValues.first << "-" << closestXValues.second << "-"
                   << obstacle_r.length << "x" << obstacle_r.width << "-"
                   << obstacle_r.x << "x" << obstacle_r.y << "-"
                   << obstacle_l.length << "x" << obstacle_l.width << "-"
                   << obstacle_l.x << "x" << obstacle_l.y << "-path_nodes.csv";
    std::string fileName = fileNameStream.str();

    // Open an output file stream for writing the CSV file
    std::string directory = "result/";
    std::string fullPath = directory + fileName;
    std::ofstream file(fullPath);
    if (!file.is_open()) {
        std::cerr << "Error opening file for writing!" << std::endl;
        return;
    }

    // Write the header row
    file << "X,Y,Z\n";

    // Write each path node to the CSV file
    for (const auto& node_position : points) {
        file << node_position.x() << "," << node_position.y() << "," << node_position.z() << std::endl;
    }

    // Write the closest x values
    file << "# Closest X Values:\n";
    file << "# X closest to y=10: " << closestXValues.first << std::endl;
    file << "# X closest to y=40: " << closestXValues.second << std::endl;

    // Write obstacle details
    file << "# Obstacle Details:\n";
    file << "# Right Obstacle:\n";
    file << "# Length: " << obstacle_r.length << std::endl;
    file << "# Width: " << obstacle_r.width << std::endl;
    file << "# X: " << obstacle_r.x << std::endl;
    file << "# Y: " << obstacle_r.y << std::endl;
    file << "# Rotation: " << obstacle_r.rotation << " degrees\n";

    file << "# Left Obstacle:\n";
    file << "# Length: " << obstacle_l.length << std::endl;
    file << "# Width: " << obstacle_l.width << std::endl;
    file << "# X: " << obstacle_l.x << std::endl;
    file << "# Y: " << obstacle_l.y << std::endl;
    file << "# Rotation: " << obstacle_l.rotation << " degrees\n";

    // Close the file stream
    file.close();

    // Inform the user that the file has been written successfully
    DEBUG_PRINT( "Path nodes have been written to " + fileName );
}

void printMaxima_points(const pcl::PointCloud<pcl::PointXYZ>& maxima ){
     // Since we know the order of points in the `maxima` point cloud, we can print labels accordingly.
    for (size_t i = 0; i < maxima.points.size(); ++i) {
        const auto& point = maxima.points[i];
        
        switch (i) {
            case 0:
                DEBUG_PRINT( "x_max Point: (" <<  point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 1:
                DEBUG_PRINT( "y_max Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 2:
                DEBUG_PRINT( "z_max Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 3:
                DEBUG_PRINT( "x_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 4:
                DEBUG_PRINT( "y_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 5:
                DEBUG_PRINT( "z_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
        }
    }
}

void printTransformed_cloud_maxima_points(const pcl::PointCloud<pcl::PointXYZ>& transformed_cloud_maxima){
    // Since we know the order of points in the `maxima` point cloud, we can print labels accordingly.
    for (size_t i = 0; i < transformed_cloud_maxima.points.size(); ++i) {
        const auto& point = transformed_cloud_maxima.points[i];
        
        switch (i) {
            case 0:
                DEBUG_PRINT( "transformed_cloud_maxima x_max Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 1:
                DEBUG_PRINT( "transformed_cloud_maxima y_max Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 2:
                DEBUG_PRINT( "transformed_cloud_maxima z_max Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 3:
                DEBUG_PRINT( "transformed_cloud_maxima x_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 4:
                DEBUG_PRINT( "transformed_cloud_maxima y_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
            case 5:
                DEBUG_PRINT( "transformed_cloud_maxima z_min Point: (" << point.x << ", " << point.y << ", " << point.z << ")" );
                break;
        }
    }
}




std::pair<Obstacle, Obstacle>create_random_obstacles() {

    // Constants
    float x_in = 0.43;
    float x_out = 3.74;
    float x_ave = (x_in + x_out) / 2.0;
    // Step 1: Randomly select diagonal between 4 and 20
    std::random_device rd;
    std::mt19937 gen(rd());
    // std::uniform_real_distribution<> diagonal_dist(4.0, 20.0);
    std::uniform_real_distribution<> diagonal_r_dist(4.0, std::min(20.0, 30.0 - x_ave));
    float diagonal_r = diagonal_r_dist(gen);

    // Step 2: Randomly choose width to length ratio between 0.1 to 0.9
    std::uniform_real_distribution<> ratio_dist(0.1, 0.9);
    float width_to_length_ratio = ratio_dist(gen);

    // Step 3: Calculate length and width from diagonal and width to length ratio
    std::uniform_int_distribution<> orientation_dist(1, 2);
    int landscape_portrait = orientation_dist(gen);

    float length, width;
    if (landscape_portrait == 1) {
        length = std::sqrt((diagonal_r * diagonal_r) / (1 + width_to_length_ratio * width_to_length_ratio));
        width = length * width_to_length_ratio;
    } else {
        width = std::sqrt((diagonal_r * diagonal_r) / (1 + width_to_length_ratio * width_to_length_ratio));
        length = width * width_to_length_ratio;
    }

    // Step 4: Choose the x coordinate of the centre of the right obstacle
    float x_r_left = x_ave + diagonal_r / 2.0 + 1.0;
    float x_r_right = std::min(x_r_left + 10.0, 30.0 - diagonal_r / 2.0 - 1.0);
    std::uniform_real_distribution<> x_r_dist(x_r_left, x_r_right);
    float centre_r_x = x_r_dist(gen);


    // Step 5: Choose the y coordinate of the centre of the obstacle
    float y_min = 40 - diagonal_r / 2 - 1;
    float y_max = 10 + diagonal_r / 2 + 1;
    std::uniform_real_distribution<> y_dist(y_max, y_min);
    float centre_r_y = y_dist(gen);

    // Step 6: Randomly choose rotation between 0 and 90 degrees
    std::uniform_real_distribution<> rotation_dist(0.0, 90.0);
    float rotation = rotation_dist(gen);

    // Create and return the obstacle
    Obstacle obstacle_r = {length, width, centre_r_x, centre_r_y, rotation};



    std::uniform_real_distribution<> diagonal_l_dist(4.0, std::min(20.0, std::abs(-40.0 + x_ave)));
    float diagonal_l = diagonal_l_dist(gen);

    // Step 2: Randomly choose width to length ratio between 0.1 to 0.9
    width_to_length_ratio = ratio_dist(gen);

    // Step 3: Calculate length and width from diagonal and width to length ratio
    landscape_portrait = orientation_dist(gen);

    if (landscape_portrait == 1) {
        length = std::sqrt((diagonal_l * diagonal_l) / (1 + width_to_length_ratio * width_to_length_ratio));
        width = length * width_to_length_ratio;
    } else {
        width = std::sqrt((diagonal_l * diagonal_l) / (1 + width_to_length_ratio * width_to_length_ratio));
        length = width * width_to_length_ratio;
    }


    // Step 4: Choose the x coordinate of the centre of the right obstacle
    float x_l_right = x_ave - diagonal_l / 2.0 - 1.0;
    float x_l_left = std::max(x_l_right - 10.0, -40.0 + diagonal_l / 2.0 + 1.0);
    std::uniform_real_distribution<> x_l_dist(x_l_left, x_l_right);
    float centre_l_x = x_l_dist(gen);


    // Step 5: Choose the y coordinate of the centre of the obstacle
    y_min = 40 - diagonal_l / 2 - 1;
    y_max = 10 + diagonal_l / 2 + 1;
    float centre_l_y = y_dist(gen);

    // Step 6: Randomly choose rotation between 0 and 90 degrees
    rotation = rotation_dist(gen);

    // Create and return the obstacle
    Obstacle obstacle_l = {length, width, centre_l_x, centre_l_y, rotation};






    // Return both obstacles as a pair
    return std::make_pair(obstacle_r, obstacle_l);
}


// Eigen::Vector3f getSetpointFromPath(const std::vector<Eigen::Vector3f>& path, const ros::Time& path_generation_time,
//                          float velocity, const ros::Time& current_time) {
//   Eigen::Vector3f setpoint;
//   int i = path.size();
//   // path contains nothing meaningful
//   if (i < 2) {
//     setpoint = (0.f,0.f,0.f);
//     return setpoint;
//   }


//     Eigen::Vector3f setpoint;

//   // path only has one segment: return end of that segment as setpoint
//   if (i == 2) {
//     setpoint = path[0];
//     return setpoint;
//   }

//   // step through the path until the point where we should be if we had traveled perfectly with velocity along it
//   Eigen::Vector3f path_segment = path[i - 3] - path[i - 2];
//   float distance_left = (current_time - path_generation_time).toSec() * velocity;
//   setpoint = path[i - 2] + (distance_left / path_segment.norm()) * path_segment;
//   for (i = path.size() - 3; i > 0 && distance_left > path_segment.norm(); --i) {
//     distance_left -= path_segment.norm();
//     path_segment = path[i - 1] - path[i];
//     setpoint = path[i] + (distance_left / path_segment.norm()) * path_segment;
//   }
//   // If we excited because we're past the last node of the path, the path is no longer valid!
//   if distance_left < path_segment.norm(){
//     setpoint = (0.f,0.f,0.f);
//     return setpoint;

//   }
//   else{
//     return setpoint;
//   }

// }


Eigen::Vector3f smoothWaypoint(float dt, Eigen::Vector3f position_, Eigen::Vector3f adapted_goto_position, Eigen::Vector3f goal_, Eigen::Vector3f actual_velocity_) {
  // If the smoothing speed is set to zero, dont smooth, aka use adapted
  // waypoint directly

  float smoothing_speed_z_ = 3.0;
  float smoothing_speed_xy_ = 10.0;
  Eigen::Vector3f smoothed_goto_position;
  Eigen::Vector3f smoothed_goto_location_ = position_;


  if (smoothing_speed_xy_ < 0.01f || smoothing_speed_z_ < 0.01f) {
    smoothed_goto_position = adapted_goto_position;
    return smoothed_goto_position;
  }

  // Smooth differently in xz than in z
  const Eigen::Array3f P_constant(smoothing_speed_xy_, smoothing_speed_xy_, smoothing_speed_z_);
  const Eigen::Array3f D_constant = 2 * P_constant.sqrt();

  const Eigen::Vector3f desired_location = adapted_goto_position;
  // Prevent overshoot when drone is close to goal
  const Eigen::Vector3f desired_velocity =
      (desired_location - goal_).norm() < 0.1 ? Eigen::Vector3f::Zero() : actual_velocity_;

  Eigen::Vector3f location_diff = desired_location - smoothed_goto_location_;
  if (!location_diff.allFinite()) {
    location_diff = Eigen::Vector3f::Zero();
  }

  Eigen::Vector3f smoothed_goto_location_velocity_ = Eigen::Vector3f::Zero();

  Eigen::Vector3f velocity_diff = desired_velocity - smoothed_goto_location_velocity_;
  if (!velocity_diff.allFinite()) {
    velocity_diff = Eigen::Vector3f::Zero();
  }

  const Eigen::Vector3f p = location_diff.array() * P_constant;
  const Eigen::Vector3f d = velocity_diff.array() * D_constant;

  smoothed_goto_location_velocity_ += (p + d) * dt;
  smoothed_goto_location_ += (desired_velocity.norm() /10.0 ) * (smoothed_goto_location_velocity_ * dt).normalized();
  // smoothed_goto_location_ +=  (smoothed_goto_location_velocity_ * dt).normalized();
  smoothed_goto_position = smoothed_goto_location_;

//   ROS_DEBUG("[WG] Smoothed GoTo location: %f, %f, %f, with dt=%f", smoothed_goto_position.x(),
//             smoothed_goto_position.y(), smoothed_goto_position.z(), dt);
    DEBUG_PRINT( "[WG] Smoothed GoTo location: " 
            << smoothed_goto_position.x() << ", " 
            << smoothed_goto_position.y() << ", " 
            << smoothed_goto_position.z() << ", with dt=" 
            << dt );




  return smoothed_goto_position;
}


// // calculate the yaw for the next waypoint
// float nextYaw(const Eigen::Vector3f& u, const Eigen::Vector3f& v) {
//   float dx = v.x() - u.x();
//   float dy = v.y() - u.y();

//   return atan2(dy, dx);
// }


float nextSmoothYaw(float dt, Eigen::Vector3f position_, Eigen::Vector3f goto_position, float curr_yaw_rad_) {
  // Use xy smoothing constant for yaw, since this makes more sense than z,
  // and we dont want to introduce yet another parameter

  float desired_setpoint_yaw_rad =
      (position_ - goto_position).normXY() > 0.1f ? nextYaw(position_, goto_position) : curr_yaw_rad_;
    
  float smoothing_speed_xy_ = 10.0;

  const float P_constant_xy = smoothing_speed_xy_;
  const float D_constant_xy = 2.f * std::sqrt(P_constant_xy);  // critically damped

  float desired_yaw_velocity = 0.0f;
  // desired_yaw_velocity = getAngularVelocity(desired_setpoint_yaw_rad, curr_yaw_rad_);
  float setpoint_yaw_rad_ = curr_yaw_rad_;
  float setpoint_yaw_velocity_ = 0.f;

  float yaw_diff = wrapAngleToPlusMinusPI(
      std::isfinite(desired_setpoint_yaw_rad) ? desired_setpoint_yaw_rad - setpoint_yaw_rad_ : 0.0f);

  const float p = yaw_diff * P_constant_xy;
  const float d = (desired_yaw_velocity - setpoint_yaw_velocity_) * D_constant_xy;

  setpoint_yaw_velocity_ += (p + d) * dt;

  DEBUG_PRINT( "setpoint_yaw_velocity_: " << setpoint_yaw_velocity_ * RAD_TO_DEG ); 
  // float max_yaw_velocity = 0.785f; // Maximum yaw velocity in radians per second
  // float max_yaw_velocity = 0.523599f;
  //  float max_yaw_velocity = 3 *  0.785f;
  // if (setpoint_yaw_velocity_ > max_yaw_velocity) {
  //       setpoint_yaw_velocity_ = max_yaw_velocity;
  //   } else if (setpoint_yaw_velocity_ < -max_yaw_velocity) {
  //       setpoint_yaw_velocity_ = -max_yaw_velocity;
  //   }

  // DEBUG_PRINT( "clamped setpoint_yaw_velocity_: " << setpoint_yaw_velocity_ * RAD_TO_DEG );
  // std::cin.get();

  setpoint_yaw_rad_ += setpoint_yaw_velocity_ * dt;
  setpoint_yaw_rad_ = wrapAngleToPlusMinusPI(setpoint_yaw_rad_);

  return setpoint_yaw_rad_;
}

Eigen::Vector3f adaptSpeed(float dt , float cruise_velocity, Eigen::Vector3f goto_position, Eigen::Vector3f position_,  Eigen::Vector3f goal_) {
  // lowpass filter the speed to get smoother accelerations
  const float filter_time_constant = 0.9f;
  const float alpha = dt / (filter_time_constant + dt);
  float speed_;
  // at startup parameters are NAN (avoid propagating)
  if (std::isfinite(cruise_velocity)) {
    speed_ = cruise_velocity;
  } else {
    speed_ = 2.f;
  }

  const float last_speed = speed_;


  // // If the goal is so close, that the speed-adapted way point would overreach
  float goal_dist = (goal_ - position_).norm();

  speed_ = alpha * speed_ + (1.f - alpha) * last_speed;
  speed_ = std::min(speed_, goal_dist);

  // Scale the pose_to_wp by the speed
  Eigen::Vector3f pose_to_wp = goto_position - position_;
  if (pose_to_wp.norm() > 0.1f) pose_to_wp.normalize();
  pose_to_wp *= speed_;

  Eigen::Vector3f adapted_goto_position = position_ + pose_to_wp;

//   ROS_INFO("[WG] Speed adapted WP: [%f %f %f].", adapted_goto_position.x(), adapted_goto_position.y(),
//            adapted_goto_position.z());
DEBUG_PRINT( "[WG] Speed adapted WP: [" 
          << adapted_goto_position.x() << " " 
          << adapted_goto_position.y() << " " 
          << adapted_goto_position.z() << "]." 
          );


  return adapted_goto_position;
}


Eigen::Vector3f findNextPosition(
    const Eigen::Vector3f& goto_position, 
    const Eigen::Vector3f& goal, 
    const std::vector<Eigen::Vector3f>& path_node_positions) 
{

    if (! path_node_positions.empty()){
        // Helper lambda to calculate the squared distance
        auto squaredDistance = [](const Eigen::Vector3f& a, const Eigen::Vector3f& b) {
            return (a - b).squaredNorm();
        };

        // Current distance from goto_position to the goal
        float current_distance_to_goal = squaredDistance(goto_position, goal);

        // Start searching from the second-to-last position in path_node_positions
        for (size_t i = path_node_positions.size() - 2; i < path_node_positions.size(); --i) {
            const auto& position = path_node_positions[i];
            float distance_to_goal = squaredDistance(position, goal);
            float distance_from_goto_position = squaredDistance(position, goto_position);

            // Check if the position is closer to the goal and further from goto_position
            if (distance_to_goal < current_distance_to_goal && distance_from_goto_position > 0) {
                return position; // Return the first position that meets the criteria
            }
        }
    }

    // If no position meets the criteria, return goto_position
    return goto_position;
}

void visualizePointCloud(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& cloud) {
    // Create a PCL Visualizer
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
    viewer->setBackgroundColor(255, 255, 255); // Set background to black

    // Add the point cloud to the viewer
    pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> intensity_distribution(cloud, "intensity");
    viewer->addPointCloud<pcl::PointXYZI>(cloud, intensity_distribution, "sample cloud");

    // Set point cloud rendering properties
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "sample cloud");

    // Add coordinate axes
    viewer->addCoordinateSystem(1.0);

    // Start the viewer loop
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100); // Render the viewer
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Sleep to avoid high CPU usage
    }

     viewer->close(); // Ensure the viewer is closed gracefully
}



Eigen::Vector3f calculateGotoPoint(
    const Eigen::Vector3f& current_position, // Current position (x, y)
    float distance,                          // Distance to the goto point
    float new_angle
) {


    // Compute the goto point
    Eigen::Vector3f goto_point;
    goto_point.x() = current_position.x() + distance * std::cos(new_angle);
    goto_point.y() = current_position.y() + distance * std::sin(new_angle);
    goto_point.z() = current_position.z();

    return goto_point;
}



EstimatedPath estimatePath(const float pos_x,const float pos_y, const float pos_z ,const float goal_x,const float goal_y,const float goal_z , const Obstacle& obstacle_r, const Obstacle& obstacle_l){
    Eigen::Vector3f pos(pos_x,pos_y,pos_z);
    Eigen::Vector3f goal(goal_x,goal_y,goal_z);
    
    auto cloud_creating_time = std::chrono::steady_clock::now();

    initializePython();

    float distance_to_goal;
    Eigen::Vector3f planner_selected_node;
    Eigen::Vector3f current_position;
    float delta_x;
    float delta_y;
    float delta_z;
    float distance_xyz;
    float cruise_velocity;

    float time_to_reach;

    float vx;
    float vy;
    float vz;
    Eigen::Quaternionf q;
    float yaw_fcu_frame_deg_;
    float pitch_fcu_frame_deg_;
    Eigen::Vector3f goto_position;
    Eigen::Vector3f dir;
    pcl::PointCloud<pcl::PointXYZ> transformed_cloud;
    Eigen::Affine3f cloud_transform; 
    pcl::PointCloud<pcl::PointXYZ> cloud;
    std::vector<Eigen::Vector3f> all_path_nodes;
    pcl::PointCloud<pcl::PointXYZ> maxima;
    FOV fov_fcu_frame_;
    pcl::PointCloud<pcl::PointXYZ> transformed_cloud_maxima;
    avoidanceOutput output; // planner output
    float curr_yaw_rad_;
    Eigen::Vector3f adapted_goto_position;
    Eigen::Vector3f  smoothed_goto_position;
    float nextYaw_rad;
    std::vector<Eigen::Vector3f> previous_path_node_positions;



    // Create an instance of avoidance::StarPlanner and pass the loaded point cloud
    LocalPlanner planner;  // Use the namespace


    DEBUG_PRINT( "Obstacle r Details:");
    DEBUG_PRINT( "Length: " << obstacle_r.length );
    DEBUG_PRINT( "Width: " << obstacle_r.width );
    DEBUG_PRINT( "X: " << obstacle_r.x );
    DEBUG_PRINT( "Y: " << obstacle_r.y );
    DEBUG_PRINT( "Rotation: " << obstacle_r.rotation << " degrees");
    

    DEBUG_PRINT( "Obstacle l Details:");
    DEBUG_PRINT( "Length: " << obstacle_l.length );
    DEBUG_PRINT( "Width: " << obstacle_l.width );
    DEBUG_PRINT( "X: " << obstacle_l.x );
    DEBUG_PRINT( "Y: " << obstacle_l.y );
    DEBUG_PRINT( "Rotation: " << obstacle_l.rotation << " degrees");


    std::pair<Obstacle, Obstacle> obstacles = std::make_pair(obstacle_r, obstacle_l);



    planner.setDefaultPx4Parameters();
    planner.dynamicReconfigureSetParams();
    

    // Eigen::Vector3f pos(0.43f, -0.14f, 10.f);        // Camera position (converted)
    Eigen::Vector3f centre = pos;
    centre.y() += 1.0f;       // Look-at target (converted)


    // Construct the quaternion to align x-axis with forward
    q = calculateQuaternionLookAt(pos,centre);
    
    yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
    DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
    pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
    DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );


    Eigen::Vector3f velocity(0.f, 0.f, 0.f);

    // planner.currently_armed_ = true;

    planner.setGoal(goal);



    goto_position = pos;
    distance_to_goal = (goto_position - goal).norm();
    velocity = calculateVelocityVector(goto_position,goal);


    while ( distance_to_goal > 10.0f) {
        DEBUG_PRINT( "distance_to_goal: " << distance_to_goal );
        // std::cin.get(); // Pauses execution until Enter is pressed


        // Set the new state in the planner with updated position and velocity
        planner.setState(goto_position, velocity, q);
      

        planner.original_cloud_vector_.clear();

        // centre = goal ;
        cloud = generatePointCloudFromPython(goto_position, centre, obstacle_r, obstacle_l);
        // std::cin.get(); // Pauses execution until Enter is pressed

        // cloud_transform = CalculateTransform(goto_position, q);
        // pcl_ros::transformPointCloud(cloud, transformed_cloud, cloud_transform);
        // Calculate the transform
        Eigen::Affine3f cloud_transform = CalculateTransform(goto_position, q);

        // Transform the point cloud
        pcl::transformPointCloud(cloud, transformed_cloud, cloud_transform);

        transformed_cloud.header.frame_id = "local_origin";
        transformed_cloud.header.stamp = cloud.header.stamp;

        maxima = removeNaNAndGetMaxima(cloud);
        printMaxima_points(maxima);
          
        updateFOVFromMaxima(fov_fcu_frame_, maxima);
        

        transformed_cloud_maxima = removeNaNAndGetMaxima(transformed_cloud);
        printTransformed_cloud_maxima_points(transformed_cloud_maxima);

        planner.original_cloud_vector_.push_back(std::move(transformed_cloud));
        planner.setFOV(0, fov_fcu_frame_);

        planner.runPlanner();
        output = planner.getAvoidanceOutput();

        // Get the current position of the drone
        current_position = planner.getPosition();

        if (!output.path_node_positions.empty() ) {
            DEBUG_PRINT( "current_position:" << current_position ); 

            DEBUG_PRINT( "Avoidance Output:" );
            DEBUG_PRINT( "Cruise Velocity: " << output.cruise_velocity );
            cruise_velocity = output.cruise_velocity;

            
            // DEBUG_PRINT( "Last Path Time: " << output.last_path_time.sec );
            // std::time_t time_t_format =  output.last_path_time.sec; // Convert ROS time to time_t

            auto duration = output.last_path_time.time_since_epoch();
            // std::time_t time_t_format = std::chrono::duration_cast<std::chrono::seconds>(duration).count();


            

            // Format time into a human-readable string
            auto seconds = std::chrono::duration_cast<std::chrono::seconds>(duration);
            auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(duration - seconds);

            // Convert seconds to time_t for formatting
            std::time_t time_t_format = seconds.count();

            char buffer[100];
            
            std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", std::localtime(&time_t_format));

            // Print the time
            // DEBUG_PRINT( "Last Path Time: " << buffer << "." << output.last_path_time.nsec << " (in nanoseconds)" );
            DEBUG_PRINT( "Last Path Time: " << buffer << "." << nanoseconds.count() << " (in nanoseconds)" );


            
            // Print each path node position
            DEBUG_PRINT( "Path Node Positions:" );
            // for (const auto& node_position : output.path_node_positions) {
            //     DEBUG_PRINT( "  (" node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
            // }

            for (size_t i = 0; i < output.path_node_positions.size() - 1; ++i) {
                const auto& node_position = output.path_node_positions[i];
                DEBUG_PRINT( "  (" << node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
            }


            planner_selected_node = output.path_node_positions[output.path_node_positions.size() - 2];
        }



        // planner_selected_node = findNextPosition(goto_position, goal, output.path_node_positions);

        
        
        // DEBUG_PRINT( "Enter 1 to visualize the point cloud, or any other key to exit..." );

        // // Wait for user input
        // int input;
        // std::cin >> input;

        // if (input == 1){



        //     pcl::PointCloud<pcl::PointXYZI> visual_point_cloud =  planner.getPointcloud();
        //     // / Wrap the point cloud in a shared pointer
        //     pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>(visual_point_cloud));
        //     visualizePointCloud(cloud_ptr);
        // }



        if (!output.path_node_positions.empty() && previous_path_node_positions != output.path_node_positions ) {

            previous_path_node_positions = output.path_node_positions;
        // if (planner_selected_node != goto_position ) {



            

            // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 0]:" << output.path_node_positions[output.path_node_positions.size() - 0] <<  std::endl;
            // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 1]:" << output.path_node_positions[output.path_node_positions.size() - 1] <<  std::endl;
            // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 2]:" << output.path_node_positions[output.path_node_positions.size() - 2] <<  std::endl;
            // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 3]:" << output.path_node_positions[output.path_node_positions.size() - 3] <<  std::endl;
            // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 4]:" << output.path_node_positions[output.path_node_positions.size() - 4] <<  std::endl;

            // std::cin.get(); // Pauses execution until Enter is pressed


            // Get the last path node position (the first element in the vector)
            // planner_selected_node = output.path_node_positions.front();
            
            // planner_selected_node = output.path_node_positions[output.path_node_positions.size() - 2];

            

            goto_position = current_position + (planner_selected_node - current_position).normalized();


            curr_yaw_rad_ = DEG_TO_RAD * getYawFromQuaternion(q);
            nextYaw_rad = nextSmoothYaw(0.1, current_position, goto_position, curr_yaw_rad_);


            adapted_goto_position =  adaptSpeed(0.1 ,  cruise_velocity, goto_position, current_position,goal);
            smoothed_goto_position =  smoothWaypoint(0.1, current_position, adapted_goto_position,  goal, velocity);
            // goto_position = planner_selected_node;
            // DEBUG_PRINT( "distance to smoothed_goto_position:" << (smoothed_goto_position - current_position).norm() ); 


            // goto_position =  smoothed_goto_position;

            // float requested_yaw = nextYaw(current_position,smoothed_goto_position) - curr_yaw_rad_ ;
            // if (requested_yaw <= 45 * DEG_TO_RAD){
            //     goto_position =  smoothed_goto_position;


            //     float roll = 0.0f, pitch = 0.0f;
            //   q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
            //           Eigen::AngleAxisf(requested_yaw + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());
            // }
            // else{
            //     float required_distance =  (smoothed_goto_position - current_position ).norm();

            //     goto_position = calculateGotoPoint(current_position, required_distance, curr_yaw_rad_, 100);

            //     float roll = 0.0f, pitch = 0.0f;
            //   q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
            //           Eigen::AngleAxisf(100 + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());
                
             


            //     // goto_position =  smoothed_goto_position;

            // }


            // float requested_yaw =  0.2 * (nextYaw(current_position,goto_position) - curr_yaw_rad_) ;
            float requested_yaw =  0.2 * (nextYaw(current_position,goto_position) - curr_yaw_rad_) ;
            DEBUG_PRINT( "requested_yaw before:" << requested_yaw  * RAD_TO_DEG ); 
            float max_yaw_velocity =  3 * 0.0785f; // Maximum yaw velocity in radians per second
            // float max_yaw_velocity = 4 * 0.0523599f;
            // // float max_yaw_velocity = 3 *  0.785f;
            if (requested_yaw > max_yaw_velocity) {
                requested_yaw = max_yaw_velocity;
            } else if (requested_yaw < -max_yaw_velocity) {
                requested_yaw = -max_yaw_velocity;
            }



            float roll = 0.0f, pitch = 0.0f;
            q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
                  Eigen::AngleAxisf(requested_yaw + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());


            // float required_distance = 0.3 * (goto_position - current_position ).norm();
                  float required_distance;
                  if (requested_yaw  < 0.0785){

                    required_distance = 0.3;
                  }
                  else{

                    required_distance = 1.15 * 0.0785/requested_yaw;

                  }

                  
                 



            goto_position = calculateGotoPoint(current_position, required_distance, requested_yaw + curr_yaw_rad_);

            DEBUG_PRINT( "requested_yaw after:" << requested_yaw  * RAD_TO_DEG ); 
            DEBUG_PRINT( "nextYaw_:" << nextYaw_rad * RAD_TO_DEG); 
            DEBUG_PRINT( "smoothed_goto_position:" << smoothed_goto_position ); 
            DEBUG_PRINT( "unmodified required_distance:" <<  (smoothed_goto_position - current_position ).norm() );
            // DEBUG_PRINT( "modified required_distance:" << (nextYaw_rad /requested_yaw) * (smoothed_goto_position - current_position ).norm() );
            DEBUG_PRINT( "goto_position:" << goto_position ); 

            DEBUG_PRINT( "distance to goto_position:" << (goto_position - current_position).norm() ); 
            // std::cin.get(); 

            


     
            // goto_position = 0.3 * smoothed_goto_position.normalized();
            // float dt = 0.1;

            // goto_position = current_position;

            // goto_position.x() += cruise_velocity * std::cos((nextYaw + curr_yaw_rad_)/2.0) * dt;
            // goto_position.y() += cruise_velocity * std::sin((nextYaw + curr_yaw_rad_)/2.0) * dt;
            // goto_position.z() = 10.0;
            


            // goto_position = planner_selected_node;
            DEBUG_PRINT( "goto_position:" << goto_position ); 

            // Store the new path nodes
            all_path_nodes.push_back(goto_position);

            distance_to_goal = (goto_position - goal).norm();


            // Calculate the distance between the current position and the last path node position (ignoring z-axis)
            delta_x = goto_position.x() - current_position.x();
            delta_y = goto_position.y() - current_position.y();
            delta_z = goto_position.z() - current_position.z();
            // distance_xyz = std::sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z );
            distance_xyz = (goto_position - current_position).norm();
            


            // Calculate the time to reach the last path node position using cruise_velocity (ignoring z-axis)
            

            time_to_reach = distance_xyz / cruise_velocity;


            // Calculate the velocity components for x and y and z axes
            vx = delta_x / time_to_reach;
            vy = delta_y / time_to_reach;
            vz = delta_z / time_to_reach;

            // Create a velocity vector
            Eigen::Vector3f velocity(vx, vy, vz);
            // velocity = (vx, vy, vz);
            DEBUG_PRINT( "velocity:" << velocity );


            // q = calculateQuaternionLookAt(current_position,goto_position);
            yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
            DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
            pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
            DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );
            
            centre = goto_position + 3.0f * (goto_position- current_position).normalized();
            DEBUG_PRINT( "centre:" << centre );

            // std::cin.get(); // Pauses execution until Enter is pressed
            // Sleep for 0.2 seconds
            


        } // end of if (!output.path_node_positions.empty()) inside the while loop
        else {
            cruise_velocity = 3.0;
            DEBUG_PRINT( "No path node positions available to update planner state." );

            
            // Eigen::Vector3f next_position = calculateNext(current_position,goal);
            dir = (goal - current_position).normalized();
            goto_position = current_position + 0.3 * dir;


            // curr_yaw_rad_ = DEG_TO_RAD * getYawFromQuaternion(q);
            // // q = nextSmoothYaw(0.1, current_position, goto_position, curr_yaw_rad_);
            // adapted_goto_position =  adaptSpeed(0.1 ,  cruise_velocity, goto_position, current_position,goal);
            // smoothed_goto_position =  smoothWaypoint(0.1, current_position, adapted_goto_position,  goal, velocity);

            // DEBUG_PRINT( "distance to smoothed_goto_position:" << (smoothed_goto_position - current_position).norm() ); 


            // // goto_position = 0.3 * smoothed_goto_position.normalized();
            // goto_position =  smoothed_goto_position;
            


            // goto_position = planner_selected_node;
            DEBUG_PRINT( "goto_position:" << goto_position ); 




            q = calculateQuaternionLookAt(current_position,goal);
            yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
            DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
            pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
            DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );




            all_path_nodes.push_back(goto_position);
            DEBUG_PRINT( " goto_position is  (" << goto_position.x() << ", " << goto_position.y() << ", " << goto_position.z() << ")" );
            distance_to_goal = (goal - goto_position).norm();

            velocity = calculateVelocityVector(goto_position,goal);
            centre = goal ;

        }//end of else (no path points found in the main while)
        // ros::Duration(1).sleep();
        
    } // end of the while



    // Print each path node position
    DEBUG_PRINT( "Path Node Positions:" );
    for (const auto& node_position : all_path_nodes) {
        DEBUG_PRINT( "  (" << node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
    }

    auto closestXValues = findClosestXAtY(all_path_nodes);

    
    


    // writePathNodes(all_path_nodes, closestXValues, obstacles);

    // Plot the path using the new function
    // plotPathAndObstacles(all_path_nodes, obstacles , closestXValues);
    // std::cin.get(); // Pauses execution until Enter is pressed

    
    // Finalize the Python interpreter
    // Py_Finalize();

 





    EstimatedPath EP = {closestXValues.first, closestXValues.second, all_path_nodes};



    return  EP;


}

Obstacle createObstacleFromTuple(const boost::python::tuple& tup) {
    if (boost::python::len(tup) != 5) {
        throw std::invalid_argument("Tuple must have exactly 5 elements");
    }
    return Obstacle{
        boost::python::extract<float>(tup[0]),
        boost::python::extract<float>(tup[1]),
        boost::python::extract<float>(tup[2]),
        boost::python::extract<float>(tup[3]),
        boost::python::extract<float>(tup[4]),
    };
}


// Eigen::Vector3f createVectorFromNumpyArray(const boost::python::object& array) {
//     if (len(array) != 3) {
//         throw std::invalid_argument("Array must have exactly 3 elements");
//     }
//     return Eigen::Vector3f(
//         boost::python::extract<float>(array[0]),
//         boost::python::extract<float>(array[1]),
//         boost::python::extract<float>(array[2])
//     );
// }

boost::python::dict convertEstimatedPathToPython(const EstimatedPath& path) {
    boost::python::dict result;

    // Add closest X values
    result["closestXForYin"] = path.closestXForYin_;
    result["closestXForYout"] = path.closestXForYout_;

    // Convert all_path_nodes (std::vector<Eigen::Vector3f>) to a Python list
    boost::python::list all_path_nodes_list;
    for (const auto& node : path.all_path_nodes_) {
        all_path_nodes_list.append(boost::python::make_tuple(node.x(), node.y(), node.z()));
    }
    result["all_path_nodes"] = all_path_nodes_list;

    return result;
}


BOOST_PYTHON_MODULE(planner_module) {

     // Expose the Obstacle struct
    boost::python::class_<Obstacle>("Obstacle")
        .def_readwrite("length", &Obstacle::length)
        .def_readwrite("width", &Obstacle::width)
        .def_readwrite("x", &Obstacle::x)
        .def_readwrite("y", &Obstacle::y)
        .def_readwrite("rotation", &Obstacle::rotation);




     // Expose the Obstacle struct
    boost::python::class_<EstimatedPath>("EstimatedPath")
        .def_readwrite("closestXForYin_", &EstimatedPath::closestXForYin_)
        .def_readwrite("closestXForYout_", &EstimatedPath::closestXForYout_)
        .def_readwrite("all_path_nodes_", &EstimatedPath::all_path_nodes_);





    // Expose Obstacle and helper functions for input conversion
    boost::python::def("createObstacleFromTuple", &createObstacleFromTuple);
    // boost::python::def("createVectorFromNumpyArray", &createVectorFromNumpyArray);

    // Expose estimatePath and the struct-to-dict converter
    boost::python::def("estimatePath", &estimatePath);
    boost::python::def("convertEstimatedPathToPython", &convertEstimatedPathToPython);
}



int main() {


//     // Obstacle Details:
//     // Length: 12.7713
//     // Width: 8.93943
//     // X: 12.2116
//     // Y: 21.1904
//     // Rotation: 66.7891 degrees
//     // Obstacle Details:
//     // Length: 10.1188
//     // Width: 4.45573
//     // X: -6.54663
//     // Y: 19.5004
//     // Rotation: 83.678 degrees


    

//     // // Create dummy argc and argv
//     // int argc = 0;
//     // char** argv = nullptr;


//     // // / Initialize ROS
//     // ros::init(argc, argv, "path_estimator"); // 'path_estimator' is the node name

//     // // Create a NodeHandle object to initialize a node
//     // ros::NodeHandle nh;

//     // ros::Time cloud_creating_time = ros::Time::now();
//     auto cloud_creating_time = std::chrono::steady_clock::now();

//     initializePython();

//     float distance_to_goal;
//     Eigen::Vector3f planner_selected_node;
//     Eigen::Vector3f current_position;
//     float delta_x;
//     float delta_y;
//     float delta_z;
//     float distance_xyz;
//     float cruise_velocity;

//     float time_to_reach;

//     // Calculate the velocity components for x and y and z axes
//     float vx;
//     float vy;
//     float vz;
//     Eigen::Quaternionf q;
//     float yaw_fcu_frame_deg_;
//     float pitch_fcu_frame_deg_;
//     Eigen::Vector3f goto_position;
//     Eigen::Vector3f dir;
//     pcl::PointCloud<pcl::PointXYZ> transformed_cloud;
//     Eigen::Affine3f cloud_transform; 
//     pcl::PointCloud<pcl::PointXYZ> cloud;
//     std::vector<Eigen::Vector3f> all_path_nodes;
//     pcl::PointCloud<pcl::PointXYZ> maxima;
//     FOV fov_fcu_frame_;
//     pcl::PointCloud<pcl::PointXYZ> transformed_cloud_maxima;
//     avoidanceOutput output; // planner output
//     float curr_yaw_rad_;
//     Eigen::Vector3f adapted_goto_position;
//     Eigen::Vector3f  smoothed_goto_position;
//     float nextYaw_rad;
//     std::vector<Eigen::Vector3f> previous_path_node_positions;





//     for (int i = 0; i < 1; i++) {
  


//         // Create an instance of avoidance::StarPlanner and pass the loaded point cloud
//         LocalPlanner planner;  // Use the namespace
//         // ros::Time::init();


//         // std::pair<Obstacle, Obstacle> obstacles = create_random_obstacles();
//         // // Extract the right and left obstacles
//         // Obstacle obstacle_r = obstacles.first;
//         // Obstacle obstacle_l = obstacles.second;

//          // Obstacle obstacle_l = {length, width, centre_l_x, centre_l_y, rotation};


//   //       obstacles:
//   // - size:
//   //     l: 11.9674
//   //     w: 10.4664
//   //     h: 20
//   //   position:
//   //     x: 11.5679
//   //     y: 20.5374
//   //     z: 0
//   //     r: 43.1407
//   // - size:
//   //     l: 5.99201
//   //     w: 8.81254
//   //     h: 20
//   //   position:
//   //     x: -10.3041
//   //     y: 28.8381
//   //     z: 0
//   //     r: 69.0868







//         // Obstacle obstacle= {l, w, x,y,r};
//         // Obstacle obstacle_r = {11.f, 3.f, 1.f, 21.f, 29.f};
//         // Obstacle obstacle_r = {11.9674f, 10.4664f, 11.5679f, 20.5374f, 43.1407f};


//         // Obstacle obstacle_r = {2.66006f, 3.30534f, 10.4921f, 32.5225f, 40.8282f};
//         // Obstacle obstacle_r = {8.96918f, 12.185f, 11.0924f, 30.0842f, 13.7424f};
//         // Obstacle obstacle_l = {13.1713f, 6.18949f, -9.34256f, 20.3827f, 45.3372f};

//         // Obstacle obstacle_r = {9.67499f, 1.95236f, 12.3713f, 16.3836f, 39.4131f};
//         // Obstacle obstacle_l = {3.17698f, 2.53774f, -1.54875f, 19.8182f, 80.8775f};

//         // could not solve this one:
//         // Obstacle obstacle_r = {1.14754f, 10.0366f, 9.90809f, 17.109f, 39.1192f};
//         // Obstacle obstacle_l = {5.60024f, 2.22729f, -3.67738f, 25.4869f, 40.3527f};

// // Obstacle obstacle_r = {3.5f, 11.9f, 4.45f, 18.85f, 37.0f};
// // Obstacle obstacle_l = {11.5f, 2.0f, -3.65f, 28.0f, 36.5f};

// //         Obstacle obstacle_r = {3.0f, 7.9f, 1.5f, 20.25f, 41.0f};
// // Obstacle obstacle_l = {7.6f, 2.0f, -7.8f, 29.1f, 27.0f};

// // Obstacle obstacle_r = {11.3f, 2.2f, -15.65f, 26.7f, 35.5f};
// // Obstacle obstacle_l = {2.0f, 12.1f, 1.8f, 18.95f, 44.0f};

// // Obstacle obstacle_r = {11.3f, 2.2f, -15.65f, 29.7f, 35.5f};
// // Obstacle obstacle_l = {2.0f, 12.1f, 1.8f, 18.95f, 44.0f};

// // Obstacle obstacle_r = {11.3f, 2.2f, -5.75f, 20.5f, 0.0f};
// // Obstacle obstacle_l = {10.2f, 2.0f, 9.6f, 20.8f, 0.0f};

// //         Obstacle obstacle_r = {2.0f, 11.6f, -4.7f, 21.2f, 26.5f};
// // Obstacle obstacle_l = {2.0f, 9.7f, 6.5f, 21.15f, 30.0f};
// //         Obstacle obstacle_r = {2.0f, 11.6f, -4.7f, 21.2f, 26.5f};
// // Obstacle obstacle_l = {2.2f, 16.1f, 6.5f, 21.15f, 30.0f};



// // Horizental right narrow
// // Obstacle obstacle_r = {19.4f, 2.3f, -1.6f, 18.45f, 0.0f};
// // Obstacle obstacle_l = {2.0f, 2.0f, -34.7f, 35.2f, 0.0f};


// // right_positive_narrow
// //         Obstacle obstacle_r = {21.6f, 1.2f, -2.1f, 16.6f, 30.0f};
// // Obstacle obstacle_l = {4.6f, 2.0f, -31.3f, 34.9f, 0.0f};

// //         Obstacle obstacle_r = {18.5f, 4.1f, 1.05f, 27.65f, 32.5f};
// // Obstacle obstacle_l = {2.0f, 2.0f, -30.4f, 29.7f, 0.0f};



// // right_negative_narrow - failed

// // Obstacle obstacle_r = {2.5f, 18.9f, 4.8f, 22.4f, 40.5f};
// // Obstacle obstacle_l = {21.1f, 3.0f, -9.15f, 19.0f, 36.0f};


// // right S shape 

// // Obstacle obstacle_r = {2.1f, 24.1f, 10.05f, 24.75f, 42.0f};
// // Obstacle obstacle_l = {10.1f, 2.0f, -0.95f, 16.1f, 40.5f};

// Obstacle obstacle_r = {2.7f, 27.2f, 9.75f, 23.95f, 42.0f};
// Obstacle obstacle_l = {10.1f, 2.0f, -0.95f, 16.1f, 40.5f};












     
//         DEBUG_PRINT( "Obstacle Details:\n";
//         DEBUG_PRINT( "Length: " << obstacle_r.length );
//         DEBUG_PRINT( "Width: " << obstacle_r.width );
//         DEBUG_PRINT( "X: " << obstacle_r.x );
//         DEBUG_PRINT( "Y: " << obstacle_r.y );
//         DEBUG_PRINT( "Rotation: " << obstacle_r.rotation << " degrees\n";
//         // return 0;


//         // Obstacle obstacle_l = {2.f, 8.f, 7.f, 20.f, 25.5f};
//         // Obstacle obstacle_l = {5.99201f, 8.81254f, -10.3041f, 28.8381f, 69.0868f};


//         // Obstacle obstacle_l = {6.70019f, 16.6313f, -10.1138f, 33.4046f, 89.6745f};

//         DEBUG_PRINT( "Obstacle Details:\n";
//         DEBUG_PRINT( "Length: " << obstacle_l.length );
//         DEBUG_PRINT( "Width: " << obstacle_l.width );
//         DEBUG_PRINT( "X: " << obstacle_l.x );
//         DEBUG_PRINT( "Y: " << obstacle_l.y );
//         DEBUG_PRINT( "Rotation: " << obstacle_l.rotation << " degrees\n";


//         std::pair<Obstacle, Obstacle> obstacles = std::make_pair(obstacle_r, obstacle_l);



//         planner.setDefaultPx4Parameters();
//         planner.dynamicReconfigureSetParams();
//         // planner.setFOV(0, FOV(0.0f, 0.0f, 59.0f, 46.0f));

//         // start with basic pose
//         // Eigen::Vector3f pos(0.43f, -0.14f, 10.f);        // Camera position (converted)
//         // Eigen::Vector3f centre(0.43f, 1.14f, 10.f);       // Look-at target (converted)

//         Eigen::Vector3f pos(0.43f, -0.14f, 10.f);        // Camera position (converted)
//         Eigen::Vector3f centre(0.43f, 1.14f, 10.f);       // Look-at target (converted)



//         // Eigen::Vector3f pos(1.f, 5.f, 0.f);        // Camera position (converted)
//         // Eigen::Vector3f centre(1.f, 10, 0.f);       // Look-at target (converted)


//         // Construct the quaternion to align Z-axis with forward
        
//         q = calculateQuaternionLookAt(pos,centre);
        
//         yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
//         DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
//         pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
//         DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );




//         Eigen::Vector3f velocity(0.f, 0.f, 0.f);

//         planner.currently_armed_ = true;
//         Eigen::Vector3f goal(3.74f, 53.12f, 10.f);
//         // Eigen::Vector3f goal(-20.f, 21.f, 0.f);
//         planner.setGoal(goal);



//         goto_position = pos;
//         distance_to_goal = (goto_position - goal).norm();
//         velocity = calculateVelocityVector(goto_position,goal);


//         while ( distance_to_goal > 5.0f) {
//             DEBUG_PRINT( "distance_to_goal: " << distance_to_goal );
//             // std::cin.get(); // Pauses execution until Enter is pressed


//             // Set the new state in the planner with updated position and velocity
//             planner.setState(goto_position, velocity, q);
          

//             planner.original_cloud_vector_.clear();

//             // centre = goal ;
//             cloud = generatePointCloudFromPython(goto_position, centre, obstacle_r, obstacle_l);
//             // std::cin.get(); // Pauses execution until Enter is pressed

//             // cloud_transform = CalculateTransform(goto_position, q);
//             // pcl_ros::transformPointCloud(cloud, transformed_cloud, cloud_transform);
//             // Calculate the transform
//             Eigen::Affine3f cloud_transform = CalculateTransform(goto_position, q);

//             // Transform the point cloud
//             pcl::transformPointCloud(cloud, transformed_cloud, cloud_transform);

//             transformed_cloud.header.frame_id = "local_origin";
//             transformed_cloud.header.stamp = cloud.header.stamp;

//             maxima = removeNaNAndGetMaxima(cloud);
//             printMaxima_points(maxima);
              
//             updateFOVFromMaxima(fov_fcu_frame_, maxima);
            

//             transformed_cloud_maxima = removeNaNAndGetMaxima(transformed_cloud);
//             printTransformed_cloud_maxima_points(transformed_cloud_maxima);

//             planner.original_cloud_vector_.push_back(std::move(transformed_cloud));
//             planner.setFOV(0, fov_fcu_frame_);

//             planner.runPlanner();
//             output = planner.getAvoidanceOutput();

//             // Get the current position of the drone
//             current_position = planner.getPosition();

//             if (!output.path_node_positions.empty() ) {
//                 DEBUG_PRINT( "current_position:" << current_position ); 

//                 DEBUG_PRINT( "Avoidance Output:" );
//                 DEBUG_PRINT( "Cruise Velocity: " << output.cruise_velocity );
//                 cruise_velocity = output.cruise_velocity;

                
//                 // DEBUG_PRINT( "Last Path Time: " << output.last_path_time.sec );
//                 // std::time_t time_t_format =  output.last_path_time.sec; // Convert ROS time to time_t

//                 auto duration = output.last_path_time.time_since_epoch();
//                 // std::time_t time_t_format = std::chrono::duration_cast<std::chrono::seconds>(duration).count();


                

//                 // Format time into a human-readable string
//                 auto seconds = std::chrono::duration_cast<std::chrono::seconds>(duration);
//                 auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(duration - seconds);

//                 // Convert seconds to time_t for formatting
//                 std::time_t time_t_format = seconds.count();

//                 char buffer[100];
                
//                 std::strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", std::localtime(&time_t_format));

//                 // Print the time
//                 // DEBUG_PRINT( "Last Path Time: " << buffer << "." << output.last_path_time.nsec << " (in nanoseconds)" );
//                 DEBUG_PRINT( "Last Path Time: " << buffer << "." << nanoseconds.count() << " (in nanoseconds)" );


                
//                 // Print each path node position
//                 DEBUG_PRINT( "Path Node Positions:" );
//                 // for (const auto& node_position : output.path_node_positions) {
//                 //     DEBUG_PRINT( "  (" node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
//                 // }

//                 for (size_t i = 0; i < output.path_node_positions.size() - 1; ++i) {
//                     const auto& node_position = output.path_node_positions[i];
//                     DEBUG_PRINT( "  (" node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
//                 }


//                 planner_selected_node = output.path_node_positions[output.path_node_positions.size() - 2];
//             }



//             // planner_selected_node = findNextPosition(goto_position, goal, output.path_node_positions);

            
            
//             // DEBUG_PRINT( "Enter 1 to visualize the point cloud, or any other key to exit..." );

//             // // Wait for user input
//             // int input;
//             // std::cin >> input;

//             // if (input == 1){



//             //     pcl::PointCloud<pcl::PointXYZI> visual_point_cloud =  planner.getPointcloud();
//             //     // / Wrap the point cloud in a shared pointer
//             //     pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>(visual_point_cloud));
//             //     visualizePointCloud(cloud_ptr);
//             // }



//             if (!output.path_node_positions.empty() && previous_path_node_positions != output.path_node_positions ) {

//                 previous_path_node_positions = output.path_node_positions;
//             // if (planner_selected_node != goto_position ) {



                

//                 // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 0]:" << output.path_node_positions[output.path_node_positions.size() - 0] <<  std::endl;
//                 // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 1]:" << output.path_node_positions[output.path_node_positions.size() - 1] <<  std::endl;
//                 // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 2]:" << output.path_node_positions[output.path_node_positions.size() - 2] <<  std::endl;
//                 // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 3]:" << output.path_node_positions[output.path_node_positions.size() - 3] <<  std::endl;
//                 // DEBUG_PRINT( "output.path_node_positions[output.path_node_positions.size() - 4]:" << output.path_node_positions[output.path_node_positions.size() - 4] <<  std::endl;

//                 // std::cin.get(); // Pauses execution until Enter is pressed


//                 // Get the last path node position (the first element in the vector)
//                 // planner_selected_node = output.path_node_positions.front();
                
//                 // planner_selected_node = output.path_node_positions[output.path_node_positions.size() - 2];

                

//                 goto_position = current_position + (planner_selected_node - current_position).normalized();


//                 curr_yaw_rad_ = DEG_TO_RAD * getYawFromQuaternion(q);
//                 nextYaw_rad = nextSmoothYaw(0.1, current_position, goto_position, curr_yaw_rad_);


//                 adapted_goto_position =  adaptSpeed(0.1 ,  cruise_velocity, goto_position, current_position,goal);
//                 smoothed_goto_position =  smoothWaypoint(0.1, current_position, adapted_goto_position,  goal, velocity);
//                 // goto_position = planner_selected_node;
//                 // DEBUG_PRINT( "distance to smoothed_goto_position:" << (smoothed_goto_position - current_position).norm() ); 


//                 // goto_position =  smoothed_goto_position;

//                 // float requested_yaw = nextYaw(current_position,smoothed_goto_position) - curr_yaw_rad_ ;
//                 // if (requested_yaw <= 45 * DEG_TO_RAD){
//                 //     goto_position =  smoothed_goto_position;


//                 //     float roll = 0.0f, pitch = 0.0f;
//                 //   q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
//                 //           Eigen::AngleAxisf(requested_yaw + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());
//                 // }
//                 // else{
//                 //     float required_distance =  (smoothed_goto_position - current_position ).norm();

//                 //     goto_position = calculateGotoPoint(current_position, required_distance, curr_yaw_rad_, 100);

//                 //     float roll = 0.0f, pitch = 0.0f;
//                 //   q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
//                 //           Eigen::AngleAxisf(100 + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());
                    
                 


//                 //     // goto_position =  smoothed_goto_position;

//                 // }


//                 // float requested_yaw =  0.2 * (nextYaw(current_position,goto_position) - curr_yaw_rad_) ;
//                 float requested_yaw =  0.2 * (nextYaw(current_position,goto_position) - curr_yaw_rad_) ;
//                 DEBUG_PRINT( "requested_yaw before:" << requested_yaw  * RAD_TO_DEG ); 
//                 float max_yaw_velocity =  3 * 0.0785f; // Maximum yaw velocity in radians per second
//                 // float max_yaw_velocity = 4 * 0.0523599f;
//                 // // float max_yaw_velocity = 3 *  0.785f;
//                 if (requested_yaw > max_yaw_velocity) {
//                     requested_yaw = max_yaw_velocity;
//                 } else if (requested_yaw < -max_yaw_velocity) {
//                     requested_yaw = -max_yaw_velocity;
//                 }



//                 float roll = 0.0f, pitch = 0.0f;
//                 q = Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
//                       Eigen::AngleAxisf(requested_yaw + curr_yaw_rad_ , Eigen::Vector3f::UnitZ());


//                 // float required_distance = 0.3 * (goto_position - current_position ).norm();
//                       float required_distance;
//                       if (requested_yaw  < 0.0785){

//                         required_distance = 0.3;
//                       }
//                       else{

//                         required_distance = 1.15 * 0.0785/requested_yaw;

//                       }

                      
                     



//                 goto_position = calculateGotoPoint(current_position, required_distance, requested_yaw + curr_yaw_rad_);

//                 DEBUG_PRINT( "requested_yaw after:" << requested_yaw  * RAD_TO_DEG ); 
//                 DEBUG_PRINT( "nextYaw_:" << nextYaw_rad * RAD_TO_DEG); 
//                 DEBUG_PRINT( "smoothed_goto_position:" << smoothed_goto_position ); 
//                 DEBUG_PRINT( "unmodified required_distance:" <<  (smoothed_goto_position - current_position ).norm() );
//                 // DEBUG_PRINT( "modified required_distance:" << (nextYaw_rad /requested_yaw) * (smoothed_goto_position - current_position ).norm() );
//                 DEBUG_PRINT( "goto_position:" << goto_position ); 

//                 DEBUG_PRINT( "distance to goto_position:" << (goto_position - current_position).norm() ); 
//                 // std::cin.get(); 

                


         
//                 // goto_position = 0.3 * smoothed_goto_position.normalized();
//                 // float dt = 0.1;

//                 // goto_position = current_position;

//                 // goto_position.x() += cruise_velocity * std::cos((nextYaw + curr_yaw_rad_)/2.0) * dt;
//                 // goto_position.y() += cruise_velocity * std::sin((nextYaw + curr_yaw_rad_)/2.0) * dt;
//                 // goto_position.z() = 10.0;
                


//                 // goto_position = planner_selected_node;
//                 DEBUG_PRINT( "goto_position:" << goto_position ); 

//                 // Store the new path nodes
//                 all_path_nodes.push_back(goto_position);

//                 distance_to_goal = (goto_position - goal).norm();


//                 // Calculate the distance between the current position and the last path node position (ignoring z-axis)
//                 delta_x = goto_position.x() - current_position.x();
//                 delta_y = goto_position.y() - current_position.y();
//                 delta_z = goto_position.z() - current_position.z();
//                 // distance_xyz = std::sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z );
//                 distance_xyz = (goto_position - current_position).norm();
                


//                 // Calculate the time to reach the last path node position using cruise_velocity (ignoring z-axis)
                

//                 time_to_reach = distance_xyz / cruise_velocity;


//                 // Calculate the velocity components for x and y and z axes
//                 vx = delta_x / time_to_reach;
//                 vy = delta_y / time_to_reach;
//                 vz = delta_z / time_to_reach;

//                 // Create a velocity vector
//                 Eigen::Vector3f velocity(vx, vy, vz);
//                 // velocity = (vx, vy, vz);
//                 DEBUG_PRINT( "velocity:" << velocity );


//                 // q = calculateQuaternionLookAt(current_position,goto_position);
//                 yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
//                 DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
//                 pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
//                 DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );
                
//                 centre = goto_position + 3.0f * (goto_position- current_position).normalized();
//                 DEBUG_PRINT( "centre:" << centre );

//                 // std::cin.get(); // Pauses execution until Enter is pressed
//                 // Sleep for 0.2 seconds
                


//             } // end of if (!output.path_node_positions.empty()) inside the while loop
//             else {
//                 cruise_velocity = 3.0;
//                 DEBUG_PRINT( "No path node positions available to update planner state." );

                
//                 // Eigen::Vector3f next_position = calculateNext(current_position,goal);
//                 dir = (goal - current_position).normalized();
//                 goto_position = current_position + 0.3 * dir;


//                 // curr_yaw_rad_ = DEG_TO_RAD * getYawFromQuaternion(q);
//                 // // q = nextSmoothYaw(0.1, current_position, goto_position, curr_yaw_rad_);
//                 // adapted_goto_position =  adaptSpeed(0.1 ,  cruise_velocity, goto_position, current_position,goal);
//                 // smoothed_goto_position =  smoothWaypoint(0.1, current_position, adapted_goto_position,  goal, velocity);

//                 // DEBUG_PRINT( "distance to smoothed_goto_position:" << (smoothed_goto_position - current_position).norm() ); 


//                 // // goto_position = 0.3 * smoothed_goto_position.normalized();
//                 // goto_position =  smoothed_goto_position;
                


//                 // goto_position = planner_selected_node;
//                 DEBUG_PRINT( "goto_position:" << goto_position ); 

  


//                 q = calculateQuaternionLookAt(current_position,goal);
//                 yaw_fcu_frame_deg_ = getYawFromQuaternion(q);
//                 DEBUG_PRINT( "yaw_fcu_frame_deg_:" << yaw_fcu_frame_deg_ );
//                 pitch_fcu_frame_deg_ = getPitchFromQuaternion(q);
//                 DEBUG_PRINT( "pitch_fcu_frame_deg_:" << pitch_fcu_frame_deg_ );




//                 all_path_nodes.push_back(goto_position);
//                 DEBUG_PRINT( " goto_position is  (" goto_position.x() << ", " << goto_position.y() << ", " << goto_position.z() << ")" );
//                 distance_to_goal = (goal - goto_position).norm();

//                 velocity = calculateVelocityVector(goto_position,goal);
//                 centre = goal ;

//             }//end of else (no path points found in the main while)
//             // ros::Duration(1).sleep();
            
//         } // end of the while



//         // Print each path node position
//         DEBUG_PRINT( "Path Node Positions:" );
//         for (const auto& node_position : all_path_nodes) {
//             DEBUG_PRINT( "  (" node_position.x() << ", " << node_position.y() << ", " << node_position.z() << ")" );
//         }

//         auto closestXValues = findClosestXAtY(all_path_nodes);

        
        
 

//         writePathNodes(all_path_nodes, closestXValues, obstacles);

//         // Plot the path using the new function
//         plotPathAndObstacles(all_path_nodes, obstacles , closestXValues);
//         // std::cin.get(); // Pauses execution until Enter is pressed

        
//         // Finalize the Python interpreter
//         // Py_Finalize();

//         EstimatedPath(closestXValues.first, closestXValues.second, all_path_nodes);
//     }





    return 0;
}


