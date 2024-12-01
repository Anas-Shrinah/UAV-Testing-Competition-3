import json
from pyproj import Proj, Transformer
import pyproj
import numpy as np
import math





def generate_segments_within_respectable(waypoints, respectable_corners):
    """
    Generate segments from waypoints and filter only those passing through the specified respectable area,
    and where the y-coordinate of the start point is less than the y-coordinate of the end point.

    Parameters:
    waypoints (np.ndarray): A 2D numpy array of shape (n, 3) where each row is a waypoint [X, Y, Z].
    respectable_corners (list of tuples): Four corners defining the respectable area [(x1, y1), ..., (x4, y4)].

    Returns:
    np.ndarray: A 3D numpy array of segments that pass through the respectable area and satisfy the y-coordinate condition.
    """
    # Ensure there are at least two waypoints to form segments
    if len(waypoints) < 2:
        return np.array([])

    # Define bounds of the respectable area
    min_x = min(corner[0] for corner in respectable_corners)
    max_x = max(corner[0] for corner in respectable_corners)
    min_y = min(corner[1] for corner in respectable_corners)
    max_y = max(corner[1] for corner in respectable_corners)

    # Create segments
    segments = np.stack((waypoints[:-1], waypoints[1:]), axis=1)

    # Check if a segment intersects the rectangle
    def segment_intersects_rectangle(start, end):
        x1, y1 = start[:2]
        x2, y2 = end[:2]

        # Check if the start y-coordinate is less than the end y-coordinate
        #remove this condition if you want all segmenets that interesects with the map
        if y1 >= y2:
            return False

        # Check if either endpoint is inside the rectangle
        if (
            (min_x <= x1 <= max_x and min_y <= y1 <= max_y) or
            (min_x <= x2 <= max_x and min_y <= y2 <= max_y)
        ):
            return True

        # Check intersection with each edge of the rectangle
        rectangle_edges = [
            ((min_x, min_y), (min_x, max_y)),  # Left edge
            ((min_x, max_y), (max_x, max_y)),  # Top edge
            ((max_x, max_y), (max_x, min_y)),  # Right edge
            ((max_x, min_y), (min_x, min_y))   # Bottom edge
        ]

        def line_segments_intersect(p1, p2, q1, q2):
            # Helper to check if two line segments intersect
            def ccw(a, b, c):
                return (c[1] - a[1]) * (b[0] - a[0]) > (b[1] - a[1]) * (c[0] - a[0])

            return ccw(p1, q1, q2) != ccw(p2, q1, q2) and ccw(p1, p2, q1) != ccw(p1, p2, q2)

        for rect_start, rect_end in rectangle_edges:
            if line_segments_intersect((x1, y1), (x2, y2), rect_start, rect_end):
                return True

        return False

    # Filter segments based on intersection and the y-coordinate condition
    filtered_segments = [segment for segment in segments if segment_intersects_rectangle(segment[0], segment[1])]

    return np.array(filtered_segments)
    

def segment_to_line_distance(segment, line_start, line_end):
    """
    Calculate the shortest distance between a segment and an infinite line.
    """
    segment_start = segment[0]
    segment_end = segment[1]

    distance_start = point_to_line_distance(segment_start, line_start, line_end)
    distance_end = point_to_line_distance(segment_end, line_start, line_end)

    if segment_intersects_line(segment_start, segment_end, line_start, line_end):
        return 0.0

    return min(distance_start, distance_end)


def segment_intersects_line(segment_start, segment_end, line_start, line_end):
    """
    Check if a segment intersects an infinite line.
    """
    x1, y1 = segment_start
    x2, y2 = segment_end
    x3, y3 = line_start
    x4, y4 = line_end

    A = y4 - y3
    B = x3 - x4
    C = x4 * y3 - x3 * y4

    sign1 = A * x1 + B * y1 + C
    sign2 = A * x2 + B * y2 + C

    return sign1 * sign2 <= 0


def point_to_line_distance(point, line_start, line_end):
    """
    Calculate the perpendicular distance from a point to a line.
    """
    x0, y0 = point
    x1, y1 = line_start
    x2, y2 = line_end

    numerator = abs((y2 - y1) * x0 - (x2 - x1) * y0 + x2 * y1 - y2 * x1)
    denominator = np.sqrt((y2 - y1) ** 2 + (x2 - x1) ** 2)
    return numerator / denominator


def find_closest_segment(segments, line_start, line_end):
    """
    Find the segment closest to a given line defined by two points.
    """
    min_distance = float('inf')
    closest_segment = None

    for segment in segments:
        distance = segment_to_line_distance(segment, line_start, line_end)
        if distance < min_distance:
            min_distance = distance
            closest_segment = segment

    return closest_segment




# Function to load the mission plan from a given file
def load_mission_plan(file_path):
    try:
        with open(file_path, 'r') as f:
            mission_data = json.load(f)
        return mission_data
    except FileNotFoundError:
        print(f"Error: File '{file_path}' not found.")
        return None
    except json.JSONDecodeError:
        print(f"Error: File '{file_path}' is not a valid JSON file.")
        return None

# Function to extract waypoints from mission data
def extract_waypoints(mission_data):
    """
    Extract waypoints from mission data for commands 22, 16, and 21.

    Parameters:
    mission_data (dict): Mission data containing a list of mission items.

    Returns:
    list: A list of waypoints with latitude, longitude, and altitude.
    """
    if not mission_data:
        return []

    waypoints = []
    mission_items = mission_data.get("mission", {}).get("items", [])

    for item in mission_items:
        # Ensure it's a SimpleItem, has valid lat/lon params, and matches the desired command types
        if (
            item.get("type") == "SimpleItem" and
            len(item.get("params", [])) >= 6 and
            item.get("command") in {22, 16, 21}  # Only include specific commands
        ):
            lat = item["params"][4]
            lon = item["params"][5]
            alt = item["params"][6]
            waypoints.append({"latitude": lat, "longitude": lon, "altitude": alt})

    return waypoints

# Function to convert waypoints to ENU coordinates relative to the home position
def convert_to_enu(waypoints, home_position):
    if not waypoints:
        print("No waypoints found to convert.")
        return []

    home_lat, home_lon, home_alt = home_position

    # Set up transformation from WGS84 (lat/lon) to ENU with home position as the origin
    wgs84 = pyproj.CRS("EPSG:4326")  # WGS84 Latitude/Longitude coordinate reference system
    enu_proj = pyproj.CRS.from_proj4(f"+proj=tmerc +lat_0={home_lat} +lon_0={home_lon} +datum=WGS84")
    transformer = Transformer.from_crs(wgs84, enu_proj, always_xy=True)

    enu_waypoints = []
    for waypoint in waypoints:
        lat = waypoint["latitude"]
        lon = waypoint["longitude"]
        alt = waypoint["altitude"]

        # Transform lat/lon to ENU East and North (relative to home)
        y, x = transformer.transform(lon, lat)

        # Calculate the ENU Up coordinate (relative altitude)
        # z = alt  # Assuming the altitude in waypoints is relative AGL
        # z = 10 #  fix z to 10


        enu_waypoints.append([x, y])

    return enu_waypoints

# Function to print waypoints in ENU coordinates
def print_enu_waypoints(enu_waypoints):
    for i, waypoint in enumerate(enu_waypoints, start=1):
        # print(f"Waypoint {i} ENU Coordinates:")
        # print(f"East: {waypoint['easting']:.2f} m, North: {waypoint['northing']:.2f} m, Up: {waypoint['up']:.2f} m\n")
        print(f"Waypoint {i} XYZ Coordinates:")
        print(f"X: {waypoint[0]:.2f} m, Y: {waypoint[1]:.2f} m\n")


def find_xy_waypoints_coordinates_from_mission_file(mission_file):
    print(f'mission_file is {mission_file}')
    mission_data = load_mission_plan(mission_file)

    if mission_data is None:
        return

    # Extract planned home position from mission data
    planned_home = mission_data.get("mission", {}).get("plannedHomePosition", None)
    if planned_home is None or len(planned_home) < 3:
        print("Error: No valid home position found in the mission file.")
        return

    home_lat, home_lon, home_alt = planned_home

    # Extract waypoints from mission data
    waypoints = extract_waypoints(mission_data)

    if not waypoints:
        print("No waypoints found in the mission file.")
        return

    # Convert waypoints to ENU coordinates relative to the home position
    enu_waypoints = convert_to_enu(waypoints, (home_lat, home_lon, home_alt))

    # Print ENU waypoints
    print_enu_waypoints(enu_waypoints)
    return enu_waypoints


def calculate_angle_with_x_axis(points):
    """
    Calculate the angle of a line with the x-axis from two points.

    Args:
        points (np.ndarray): A 2x2 numpy array [[x1, y1], [x2, y2]].

    Returns:
        float: Angle in degrees between the line and the x-axis.
    """
    x1, y1 = points[0]
    x2, y2 = points[1]

    # Calculate deltas
    dx = x2 - x1
    dy = y2 - y1

    # Calculate the angle in radians and convert to degrees
    angle_radians = math.atan2(dy, dx)
    angle_degrees = math.degrees(angle_radians)

    return angle_degrees


def find_segment_of_interest(mission_file):
    respectable_corners = [(30, 10), (30, 40), (-40, 10), (-40, 40)]
    middel_line_start = (-5, 10)
    middel_line_end = (-5, 40)

    waypoints = find_xy_waypoints_coordinates_from_mission_file(mission_file)

    segments_crossing_map = generate_segments_within_respectable(waypoints, respectable_corners)
    selected_segment = find_closest_segment(segments_crossing_map, middel_line_start, middel_line_end)


    rounded_segment = np.round(selected_segment, 2)
    rotation_angle = calculate_angle_with_x_axis(rounded_segment)

    # Add a third value (10) to each array
    rounded_segment = np.hstack([rounded_segment, np.full((2, 1), 10)])

 
    

    return rounded_segment, rotation_angle





# Main function to load mission, extract waypoints, convert to ENU, and print
def main():
    mission_file = "/home/anas/Aerialist/case_studies/mission1.plan"  # Replace with your mission file path
    mission_data = load_mission_plan(mission_file)

    if mission_data is None:
        return

    # Extract planned home position from mission data
    planned_home = mission_data.get("mission", {}).get("plannedHomePosition", None)
    if planned_home is None or len(planned_home) < 3:
        print("Error: No valid home position found in the mission file.")
        return

    home_lat, home_lon, home_alt = planned_home

    # Extract waypoints from mission data
    waypoints = extract_waypoints(mission_data)

    if not waypoints:
        print("No waypoints found in the mission file.")
        return

    # Convert waypoints to ENU coordinates relative to the home position
    enu_waypoints = convert_to_enu(waypoints, (home_lat, home_lon, home_alt))

    # Print ENU waypoints
    print_enu_waypoints(enu_waypoints)

if __name__ == "__main__":
    main()

