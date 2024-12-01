import random
import numpy as np
from typing import List
from aerialist.px4.drone_test import DroneTest
from aerialist.px4.obstacle import Obstacle
from testcase import TestCase
from local_planner.callPlanner import estimate
from local_planner.read_latAndLong import find_segment_of_interest

from aerialist.px4 import file_helper
import math




# import aerialist
# print(aerialist.__file__)

# input()



class RandomGenerator(object):
    min_size = Obstacle.Size(2, 2, 15)
    max_size = Obstacle.Size(20, 20, 25)
    min_position = Obstacle.Position(5, 5, 0, 0)
    max_position = Obstacle.Position(50, 50, 0, 90)

    def __init__(self, case_study_file: str) -> None:
        self.case_study = DroneTest.from_yaml(case_study_file)
        dron_config = self.case_study.drone
        if dron_config is not None:
            self.mission_file = dron_config.mission_file

    @staticmethod
    def calculate_angle(x1, y1, x2, y2):
        """
        Calculate the angle between the line defined by (x1, y1) and (x2, y2) and the x-axis.

        Args:
        x1, y1: Coordinates of the first point.
        x2, y2: Coordinates of the second point.

        Returns:
        Angle in degrees between the line and the positive x-axis.
        """
        # Calculate the differences in coordinates
        dx = x2 - x1
        dy = y2 - y1
        
        # Calculate the angle using atan2
        angle_radians = math.atan2(dy, dx)
        
        # Convert the angle to degrees
        angle_degrees = math.degrees(angle_radians)
        
        return angle_degrees

    @staticmethod
    def find_x_on_line(x1, y1, x2, y2, y_point):
        """
        Find the x-coordinate corresponding to a given y-coordinate on the line
        passing through (x1, y1) and (x2, y2).

        Args:
        x1, y1: Coordinates of the first point.
        x2, y2: Coordinates of the second point.
        y_point: The y-coordinate for which the x-coordinate needs to be found.

        Returns:
        x_point: The x-coordinate on the line corresponding to y_point.
        """
        # Ensure the line is not vertical (x1 == x2)
        if x1 == x2:
            return x1
        
        # Calculate the slope (m) of the line
        slope = (y2 - y1) / (x2 - x1)
        
        # Equation of line: y = m * (x - x1) + y1
        # Rearrange to find x: x = (y - y1) / m + x1
        x_point = (y_point - y1) / slope + x1
        
        return x_point

    # Function to create a random obstacle
    def create_random_obstacle(self,x_in,y_in,x_out, y_out,landscape_portrait):
        
        x_ave =(x_in + x_out) / 2
        x_r_boarder = 30
        x_l_boarder = -40
        y_top_boarder = 40
        y_bottom_boarder = 10
        

        # Randomly create right box 
        # Step 1: Randomly select diagonal

        min_range = min(10, 3 * min(x_r_boarder - x_ave , (x_ave - x_l_boarder)/2 ))
        max_range = min(25 ,3 * min(x_r_boarder - x_ave , (x_ave - x_l_boarder)/2 ))
        diagonal_r = random.uniform(min_range , max_range )
        

        # Step 2: Randomly choose width to length ratio between 0.1 to 0.5
        width_to_length_ratio = random.uniform(0.3, 0.7)

        # Step 3: Calculate length and width from diagonal and width to length ratio

        # landscape_portrait = random.randint(1,2)


        if landscape_portrait  == 1:
            length = math.sqrt(diagonal_r**2 / (1 + width_to_length_ratio**2))
            width = length * width_to_length_ratio
            rotation = random.uniform(0, 0.7 * self.calculate_angle(x_in, y_in, x_out,y_out))

            x_shift = -1* length / 6
        else:

            width = math.sqrt(diagonal_r**2 / (1 + width_to_length_ratio**2))

            length = width * width_to_length_ratio

            rotation = random.uniform(0.3 * self.calculate_angle(x_in, y_in, x_out,y_out), 90)

            x_shift =  width / 6


        # Step 5: Choose the y coordinate of the center of the obstacle
        y_min = y_top_boarder - diagonal_r / 2 - 1
        y_max = y_bottom_boarder + diagonal_r / 2 + 1
        center_r_y = random.uniform(y_max, y_min)
        # print(f'center_y is {center_y}')


        center_r_x = self.find_x_on_line(x_in, y_in, x_out, y_out, center_r_y) + x_shift 
        # print(f'center_r_x is {center_r_x}')


        print(f"generated obstacle at (x: {center_r_x}, y: {center_r_y}) with dimensions (length: {length}, width: {width}) and rotation: {rotation} degrees")
        size = Obstacle.Size(l=length, w=width, h=20)  
        position = Obstacle.Position(x=center_r_x, y=center_r_y, z=0, r=rotation) 

        # Create an Obstacle instance
        obstacle_random = Obstacle(size=size, position=position)
        return obstacle_random

    def create_random_s_obstacle(self,x_in,y_in,x_out, y_out,right_or_left, narrow):


        # x_in = 5
        # y_in = 10
        # x_out = 5.5
        # y_out = 40
        x_ave =(x_in + x_out) / 2
        x_r_boarder = 30
        x_l_boarder = -40

        
        # Step 6: Randomly choose rotation between 0 and 90 degrees
        

        # Randomly create right box 
        # Step 1: Randomly select diagonal between 4 and 20
        # diagonal_r = random.uniform(10, min(20 , 30 - x_ave))
        min_range = min(15, 3 * min(x_r_boarder - x_ave , (x_ave - x_l_boarder)/2 ))
        max_range = min(5 ,3 * min(x_r_boarder - x_ave , (x_ave - x_l_boarder)/2 ))
        diagonal_r = random.uniform(min_range , max_range )
        

        # Step 2: Randomly choose width to length ratio between 0.1 to 0.9
        # width_to_length_ratio = random.uniform(0.1, 0.5)

        # Step 3: Calculate length and width from diagonal and width to length ratio

        # landscape_portrait = random.randint(1,2)

        landscape_portrait = right_or_left
        if landscape_portrait  == 1:
            width = 2
            length = math.sqrt(diagonal_r**2 - width**2)
            
            rotation = random.uniform(30, 0.7 * self.calculate_angle(x_in, y_in, x_out,y_out))

            x_shift = -1* length / 6
        else:

            length = 2
            width = math.sqrt(diagonal_r**2 - length**2)

        
            rotation = random.uniform(0.3 * self.calculate_angle(x_in, y_in, x_out,y_out), 60)

            x_shift =  width / 6



        # Step 5: Choose the y coordinate of the center of the obstacle
        y_min= 30 - diagonal_r / 2 - 1
        y_max = 10 + diagonal_r / 2 + 1
        center_r_y = random.uniform(y_max, y_min)



        center_r_x = self.find_x_on_line(x_in, y_in, x_out, y_out, center_r_y) + x_shift 


        
        print(f"generated obstacle at (x: {center_r_x}, y: {center_r_y}) with dimensions (length: {length}, width: {width}) and rotation: {rotation} degrees")
        size = Obstacle.Size(l=length, w=width, h=20)  
        position = Obstacle.Position(x=center_r_x, y=center_r_y, z=0, r=rotation) 

        # Create an Obstacle instance
        obstacle_first = Obstacle(size=size, position=position)


        if right_or_left == 1:

            # length of the box produced with portrait 1 is the width of the other type of boxes 
            length =  obstacle_first.size.w 
            width = 1.75 * obstacle_first.size.l
            rotation = obstacle_first.position.r

            # narrow = 1
            if narrow == 1:

                x_r = min( 30 - math.sqrt(length**2 + width **2) / 2 - 1 ,obstacle_first.position.x + (obstacle_first.size.l / 2 ) * math.cos( math.radians(obstacle_first.position.r)) + 5 + 0.5 * length) 
                y_r = min( 40 - math.sqrt(length**2 + width **2) / 2 - 1 ,obstacle_first.position.y + (obstacle_first.size.w / 2 ) * math.sin( math.radians(obstacle_first.position.r))  + 0.5 * width)

            else:

                x_r = min ( 30 - math.sqrt(length**2 + width **2) / 2 - 1 ,obstacle_first.position.x + (obstacle_first.size.l  / 2 ) * math.cos( math.radians(obstacle_first.position.r)) + 10 + 0.5 * width )
                y_r = max(10 + math.sqrt(length**2 + width **2) *  math.sin( math.radians(obstacle_first.position.r)) / 2 + 1, min( 40 - math.sqrt(length**2 + width **2) * math.sin( math.radians(obstacle_first.position.r)) / 2 - 1 ,obstacle_first.position.y + (obstacle_first.size.w / 2 ) * math.sin( math.radians(obstacle_first.position.r))  + 2 + 0.5 * length))

        else:
            length = 1.75 * obstacle_first.size.w 
            width = obstacle_first.size.l
            rotation = obstacle_first.position.r

            # narrow = 1
            if narrow == 1:

                x_r = max ( -40 + math.sqrt(length**2 + width **2) / 2 + 1 ,obstacle_first.position.x  - (obstacle_first.size.w / 2 ) * math.cos( math.radians(obstacle_first.position.r)) - 5 -0.5 * length )
                y_r = min( 40 - math.sqrt(length**2 + width **2) / 2 - 1 ,obstacle_first.position.y  + (obstacle_first.size.l / 2 ) * math.sin( math.radians(obstacle_first.position.r))  + 0.5 * width)
            else:
                x_r = max ( -40 + math.sqrt(length**2 + width **2) / 2 + 1 ,obstacle_first.position.x  - (obstacle_first.size.w / 2 ) * math.cos( math.radians(obstacle_first.position.r)) - 10 -0.5 * width )
                y_r = min( 40 - math.sqrt(length**2 + width **2) / 2 - 1 ,obstacle_first.position.y + (obstacle_first.size.l / 2 ) * math.sin( math.radians(obstacle_first.position.r))  +2+ 0.5 * length)


        print(f"generated obstacle at (x: {x_r}, y: {y_r}) with dimensions (length: {length}, width: {width}) and rotation: {rotation} degrees")
        size = Obstacle.Size(l=length, w=width, h=20)  
        position = Obstacle.Position(x=x_r, y=y_r, z=0, r=rotation) 

        # Create an Obstacle instance
        obstacle_second = Obstacle(size=size, position=position)
        return obstacle_first, obstacle_second






        

    
    def generate(self, budget: int) -> List[TestCase]:
        test_cases = []
        for i in range(budget):
            size = Obstacle.Size(
                l=random.uniform(self.min_size.l, self.max_size.l),
                w=random.uniform(self.min_size.w, self.max_size.w),
                h=random.uniform(self.min_size.h, self.max_size.h),
            )
            position = Obstacle.Position(
                x=random.uniform(self.min_position.x, self.max_position.x),
                y=random.uniform(self.min_position.y, self.max_position.y),
                z=0,  # obstacles should always be place on the ground
                r=random.uniform(self.min_position.r, self.max_position.r),
            )
            # obstacle = Obstacle(size, position)



            # print(f'self.case_study is {self.case_study_file_}')
            # /home/anas/Aerialist

            # input()
            respectable_corners = [(30, 10), (30, 40), (-40, 10), (-40, 40)]

            selected_segment, rotation_angle  = find_segment_of_interest(self.mission_file)


            # Extract the first and second arrays
            pos = selected_segment[0]  # First row
            goal = selected_segment[1]  # Second row

            expected_min_distance = 10

            while  expected_min_distance > 2 or expected_min_distance <0.7:

                # obstacle = self.create_random_obstacle(pos[0],pos[1],goal[0],goal[1],2)
                # obstacle_for_estimate = (obstacle.size.l,obstacle.size.w,obstacle.position.x,obstacle.position.y,obstacle.position.r)



                # # Create the size and position objects
                # size = Obstacle.Size(l=0, w=0, h=0)  # l=0, w=0, h=0
                # position = Obstacle.Position(x=0, y=0, z=0, r=0)  # x=0, y=0, z=0, r=0

                # # Create an Obstacle instance
                # obstacle_0 = Obstacle(size=size, position=position)
                # obstacle_0_for_estimate = (obstacle_0.size.l,obstacle_0.size.w,obstacle_0.position.x,obstacle_0.position.y,obstacle_0.position.r)




                if rotation_angle < 90:
                  
                    right_or_left = 0
                else: 
                    right_or_left = 1

                narrow = random.randint(0, 1)
                   

                obstacle_right, obstacle_left = self.create_random_s_obstacle(pos[0],pos[1],goal[0],goal[1],right_or_left, narrow)
                obstacles = [obstacle_right, obstacle_left]
                obstacle_for_estimate_r = (obstacle_right.size.l,obstacle_right.size.w,obstacle_right.position.x,obstacle_right.position.y,obstacle_right.position.r)
                obstacle_for_estimate_l = (obstacle_left.size.l,obstacle_left.size.w,obstacle_left.position.x,obstacle_left.position.y,obstacle_left.position.r)


            

                expected_min_distance = estimate(pos, goal, obstacle_for_estimate_r, obstacle_for_estimate_l)

                print(f'expected_min_distance is  {expected_min_distance}')



            # size = Obstacle.Size(l=10.37, w=2, h=20)  # l=0, w=0, h=0
            # position = Obstacle.Position(x=0.012, y=20.96, z=0, r=44.06)  # x=0, y=0, z=0, r=0
            # obstacle_right = Obstacle(size=size, position=position)


            # size = Obstacle.Size(l=0.2, w=1.82, h=20)  # l=0, w=0, h=0
            # position = Obstacle.Position(x=8.84, y=22.57, z=0, r=44.06)  # x=0, y=0, z=0, r=0
            # obstacle_left = Obstacle(size=size, position=position)





            # obstacles = [obstacle_right, obstacle_left]
            # expected_min_distance = 0.9

           

            if expected_min_distance < 5:

                test = TestCase(self.case_study, obstacles)
                try:
                    test.execute()
                    distances = test.get_distances()
                    print(f"minimum_distance:{min(distances)}")
                    test.plot()
                    if min(distances) <= 1.5:
                        test_cases.append(test)
                except Exception as e:
                    print("Exception during test execution, skipping the test")
                    print(e)

        ### You should only return the test cases
        ### that are needed for evaluation (failing or challenging ones)
        return test_cases


if __name__ == "__main__":
    generator = RandomGenerator("case_studies/mission1.yaml")
    generator.generate(3)
