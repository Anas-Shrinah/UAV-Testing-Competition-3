
import numpy as np
import sys
import os
from local_planner.min_distance_calc import min_distance_to_obstacles_helper



sys.path.append(os.path.expanduser('~/UAV-Testing-Competition/snippets/local_planner/build'))

import planner_module

# print(sys.path)


# # Define inputs
# # obstacle_r = (5.0, 2.0, 1.0, 1.5, 45.0)  # Obstacle tuple
# # obstacle_l = (4.0, 3.0, -1.0, 2.0, 30.0)

# # obstacle_r = (2.7, 27.2, 9.75, 23.95, 42.0)
# # obstacle_l = (10.1, 2.0, -0.95, 16.1, 40.5)

# obstacle_r = (18.5, 4.1, 1.05, 27.65, 32.5)
# obstacle_l = (2.0, 2.0, -30.4, 29.7, 0.0)



# pos = np.array([0.43, -0.14, 10.0])
# goal = np.array([3.74, 53.12, 10.0])

# # Convert inputs
# obstacle_r_cpp = planner_module.createObstacleFromTuple(obstacle_r)
# obstacle_l_cpp = planner_module.createObstacleFromTuple(obstacle_l)

# # Call the C++ function
# estimated_path = planner_module.estimatePath(pos[0],pos[1],pos[2], goal[0],goal[1],goal[2], obstacle_r_cpp, obstacle_l_cpp)

# # Convert the result to a Python dictionary
# result_dict = planner_module.convertEstimatedPathToPython(estimated_path)

# # Access results
# print("Closest X for Y = 10:", result_dict["closestXForYin"])
# print("Closest X for Y = 40:", result_dict["closestXForYout"])

# all_path_nodes = result_dict["all_path_nodes"]
# print("All Path Nodes:", all_path_nodes)





# print(f'min_distance_to_obstacles_helper() is {min_distance_to_obstacles_helper(obstacle_r, obstacle_l,all_path_nodes)}')


def estimate(pos, goal, obstacle_r, obstacle_l):



	# Convert inputs
	obstacle_r_cpp = planner_module.createObstacleFromTuple(obstacle_r)
	obstacle_l_cpp = planner_module.createObstacleFromTuple(obstacle_l)

	# Call the C++ function
	estimated_path = planner_module.estimatePath(pos[0],pos[1],pos[2], goal[0],goal[1],goal[2], obstacle_r_cpp, obstacle_l_cpp)

	# Convert the result to a Python dictionary
	result_dict = planner_module.convertEstimatedPathToPython(estimated_path)
	all_path_nodes = result_dict["all_path_nodes"]
	return min_distance_to_obstacles_helper(obstacle_r, obstacle_l,all_path_nodes)








