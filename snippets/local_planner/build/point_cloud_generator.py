import copy
import numpy as np
import open3d as o3d
import json
import matplotlib.pyplot as plt


# Suppress Open3D log messages
o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)


# def generate_point_cloud(camera_position_x, camera_position_y, camera_position_z, look_at_x, look_at_y, look_at_z):
# def generate_point_cloud(camera_position_x, camera_position_y, camera_position_z, look_at_x, look_at_y, look_at_z,
#                          obstacle1_length, obstacle1_width, obstacle1_x, obstacle1_y, obstacle1_rotation,
#                          obstacle2_length, obstacle2_width, obstacle2_x, obstacle2_y, obstacle2_rotation):
def generate_point_cloud(camera_position_x, camera_position_y, camera_position_z,  # Note: the order is (x, z, y)
                         look_at_x, look_at_y, look_at_z,  # Same ordering (x, z, y)
                         obstacle1, obstacle2):
    # Access obstacle1 properties from the dictionary
    obstacle1_length = obstacle1.get("length")
    obstacle1_width = obstacle1.get("width")
    obstacle1_x = obstacle1.get("x")
    obstacle1_y = obstacle1.get("y")
    obstacle1_rotation = obstacle1.get("rotation")

    # Access obstacle2 properties from the dictionary
    obstacle2_length = obstacle2.get("length")
    obstacle2_width = obstacle2.get("width")
    obstacle2_x = obstacle2.get("x")
    obstacle2_y = obstacle2.get("y")
    obstacle2_rotation = obstacle2.get("rotation")

    img_width, img_height = (640, 480)

    # Define the camera position and look-at target
    eye = [camera_position_x, camera_position_y, camera_position_z]
    center = [look_at_x, look_at_y, look_at_z]
    up = [0, 1, 0]  # camera orientation
    # print(f' position is eye : {eye} and lookat is {center}')

    # Create a simple scene with a few boxes
    # box1 = o3d.geometry.TriangleMesh.create_box(width=10, height=20, depth=2).translate([-5, 0, 20])
    # box1 = o3d.geometry.TriangleMesh.create_box(width=5, height=100, depth=10).translate([20 , 0, -10]) # going from y0 to y ++
    # box1 = o3d.geometry.TriangleMesh.create_box(width=10, height=100, depth=5).translate([0 , 0, 20]) # going from x0 to x ++
    # box1 = o3d.geometry.TriangleMesh.create_box(width=5, height=100, depth=2).translate([-10.5 , 0, 2])
    # Create a simple scene with a few boxes
    # Define the angle by which you want to rotate the box (in degrees)
    # rotation_angle_degrees =  -29  # Example: 45 degrees

    if obstacle1_length > 0:
        rotation_angle_degrees =  -1 * obstacle1_rotation  # Example: 45 degrees
        # print(f'rotation_angle_degrees is {rotation_angle_degrees}')
        rotation_angle_radians = np.radians(rotation_angle_degrees)  # Convert to radians
        # # build the box
        # box1 = o3d.geometry.TriangleMesh.create_box(width=11, height=20, depth=3)
        # print(f'obstacle1_length is {obstacle1_length}')
        # print(f'obstacle1_width is {obstacle1_width}')
        box1 = o3d.geometry.TriangleMesh.create_box(width=obstacle1_length, height=20, depth=obstacle1_width)
        # # Define the rotation matrix for rotating around the z-axis (x-y plane rotation)
        center_box = box1.get_center()
        R = box1.get_rotation_matrix_from_axis_angle([0, rotation_angle_radians, 0])
        # # rotate and translate the box
        # box1 = box1.rotate(R,center_box).translate([-4.5, 0,  19.5])

        cornere1_x = obstacle1_x - obstacle1_length / 2
        cornere1_y = obstacle1_y - obstacle1_width / 2
        # print(f'cornere1_x is {cornere1_x}')
        # print(f'cornere1_y is {cornere1_y}')

        box1 = box1.rotate(R,center_box).translate([cornere1_x, 0,  cornere1_y])
        # box1 = box1.translate([0, 0,  20])


    if obstacle2_length > 0:
        # Create a simple scene with a few boxes
        # Define the angle by which you want to rotate the box (in degrees)
        # rotation_angle_degrees = -25.5  # Example: 45 degrees
        rotation_angle_degrees = -1 * obstacle2_rotation
        rotation_angle_radians = np.radians(rotation_angle_degrees)  # Convert to radians
        # build the box
        # box2 = o3d.geometry.TriangleMesh.create_box(width=2, height=20, depth=8)
        box2 = o3d.geometry.TriangleMesh.create_box(width=obstacle2_length, height=20, depth=obstacle2_width)
        center_box = box2.get_center()

        # Define the rotation matrix for rotating around the z-axis (x-y plane rotation)
        R = box2.get_rotation_matrix_from_axis_angle([0, rotation_angle_radians, 0])
        # rotate and translate the box
        # box2 = box2.rotate(R,center_box).translate([6, 0,  16])
        cornere2_x = obstacle2_x - obstacle2_length / 2
        cornere2_y = obstacle2_y - obstacle2_width / 2
        
        box2 = box2.rotate(R,center_box).translate([cornere2_x, 0,  cornere2_y])


    # box1 = o3d.geometry.TriangleMesh.create_box(width=1/10, height=1/10, depth=1/10).translate([-0.5/10, -0.5/10, 10 + (-0.5)/10])
    # box2 = o3d.geometry.TriangleMesh.create_box(width=1, height=2, depth=1).translate([2, 0, 0])
    plane = o3d.geometry.TriangleMesh.create_box(width=200, height=0.1, depth=200).translate([-100, -0.1, -100])

    # mat = o3d.visualization.rendering.Material()
    mat = o3d.visualization.rendering.MaterialRecord()
    mat.shader = 'defaultUnlit'

    renderer_pc = o3d.visualization.rendering.OffscreenRenderer(img_width, img_height)
    if obstacle1_length > 0:
        renderer_pc.scene.add_geometry("box1", box1, mat)
    if obstacle2_length > 0:
        renderer_pc.scene.add_geometry("box2", box2, mat)
    renderer_pc.scene.add_geometry("plane", plane, mat)

    # Set camera projection
    vertical_field_of_view = 46.0
    aspect_ratio = img_width / img_height
    near_plane = 0.2
    far_plane = 15.0
    fov_type = o3d.visualization.rendering.Camera.FovType.Vertical
    renderer_pc.scene.camera.set_projection(vertical_field_of_view, aspect_ratio, near_plane, far_plane, fov_type)

    # center = [0, 5, 0]  # look_at target
    # eye = [10,5,0]  # camera position
    # up = [0, 1, 0]  # camera orientation
    renderer_pc.scene.camera.look_at(center, eye, up)

    depth_image = renderer_pc.render_to_depth_image(z_in_view_space=True)
    depth_array = np.asarray(depth_image)
    depth_array_flipped = np.fliplr(depth_array)

    # plt.imshow(depth_array_flipped)
    # # np.save('depth', np.asarray(depth_image))
    # plt.savefig('depth.png')
    # plt.close()


    depth_array = np.nan_to_num(depth_array_flipped, nan=far_plane, posinf=far_plane, neginf=far_plane)

    intrinsic = o3d.camera.PinholeCameraIntrinsic(img_width, img_height, img_width / (2 * np.tan(np.radians(vertical_field_of_view) / 2)), img_height / (2 * np.tan(np.radians(vertical_field_of_view) / 2)), img_width / 2, img_height / 2)
    extrinsic = np.eye(4)
    depth_image_o3d = o3d.geometry.Image(depth_array)

    # Create point cloud from depth image
    pcd_from_depth = o3d.geometry.PointCloud.create_from_depth_image(
        depth_image_o3d, 
        intrinsic, 
        extrinsic,
        depth_scale=1.0,
        depth_trunc=far_plane,
        stride=1
    )

    # Convert the point cloud to a NumPy array
    points_array = np.asarray(pcd_from_depth.points)

    # Filter out points with Z values equal to far_plane
    # far_plane = 50.0  # Set this to your far plane distance
    filtered_points = points_array[points_array[:, 2] < far_plane]

    # Create a new point cloud with the filtered points
    pcd_filtered = o3d.geometry.PointCloud()
    pcd_filtered.points = o3d.utility.Vector3dVector(filtered_points)

    # Optional: Downsample the filtered point cloud
    pcd_sampled = pcd_filtered.voxel_down_sample(voxel_size=0.05)



    # pcd_sampled = pcd_from_depth.voxel_down_sample(voxel_size=0.005)
    points = np.asarray(pcd_sampled.points)

    # Return the list of points as dictionaries
    point_list = [{'x': float(p[0]), 'y': float(p[1]), 'z': float(p[2])} for p in points]
    # print(point_list[0])
    return point_list

if __name__ == "__main__":
    point_cloud = generate_point_cloud()
    # print(point_cloud)  # Print the list of points for the C++ script to read
    # print(point_cloud.shape())
