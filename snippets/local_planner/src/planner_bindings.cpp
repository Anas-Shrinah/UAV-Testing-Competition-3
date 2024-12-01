#include <boost/python.hpp>
#include "../include/local_planner_v1.h"
#include "../include/common.h"

BOOST_PYTHON_MODULE(planner_module) {
    // Register Eigen::Vector3f to Python converter
    to_python_converter<Eigen::Vector3f, Vec3f_to_python>();

    // Expose Obstacle and helper functions for input conversion
    boost::python::def("createObstacleFromTuple", &createObstacleFromTuple);
    boost::python::def("createVectorFromNumpyArray", &createVectorFromNumpyArray);

    // Expose estimatePath and the struct-to-dict converter
    boost::python::def("estimatePath", &estimatePath);
    boost::python::def("convertEstimatedPathToPython", &convertEstimatedPathToPython);
}