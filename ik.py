import numpy as np
from ikpy.chain import Chain
from ikpy.link import OriginLink
from ikpy.link import URDFLink as Link

# 1. Define the kinematic chain
# This is a simplified, generic 6DoF definition for demonstration.
# For a real robot, you would typically import a URDF file.
# my_chain = Chain.from_urdf_file("your_robot_6dof.urdf") 

# A simple hand-coded 6DoF chain:
# Link lengths and axes are illustrative. Real values depend on your robot.
my_chain = Chain(name="generic_6dof_chain", links=[
    OriginLink(),
    Link(name="link1", bounds=[-np.pi, np.pi], origin_translation=[0, 0, 0.1], origin_orientation=[0, 0, 0], rotation=[0, 0, 1]),
    Link(name="link2", bounds=[-np.pi, np.pi], origin_translation=[0, 0, 0.4], origin_orientation=[0, 0, 0], rotation=[0, 1, 0]),
    Link(name="link3", bounds=[-np.pi, np.pi], origin_translation=[0, 0, 0.4], origin_orientation=[0, 0, 0], rotation=[0, 1, 0]),
    Link(name="link4", bounds=[-np.pi, np.pi], origin_translation=[0.1, 0, 0], origin_orientation=[0, 0, 0], rotation=[1, 0, 0]),
    Link(name="link5", bounds=[-np.pi, np.pi], origin_translation=[0.1, 0, 0], origin_orientation=[0, 1, 0], rotation=[0, 1, 0]),
    Link(name="link6", bounds=[-np.pi, np.pi], origin_translation=[0.05, 0, 0], origin_orientation=[0, 0, 0], rotation=[1, 0, 0])
])

# 2. Define the target position in meters
# This is a 3D point (x, y, z) that the end-effector should reach
target_position = [0.5, 0.2, 0.6] 

# You can also specify a target orientation (roll, pitch, yaw in radians) 
# or target a specific axis orientation.
# For a full 6DoF pose target, you often target all axes ('all').
# Note: Full 6DoF orientation solving can be complex and may require a specific URDF setup.
target_orientation = [0, np.pi/2, 0] # Example: target an orientation (pitch 90 degrees)

# 3. Compute the inverse kinematics
# This function returns the joint angles required to reach the target
# initial_motors_positions is often the current or a starting position (e.g., home position)
initial_positions = [0] * 6
# For position and orientation:
ik_angles = my_chain.inverse_kinematics(
    target_position=target_position,
)

# For position only (if orientation is less critical):
# ik_angles_pos_only = my_chain.inverse_kinematics(target_position=target_position)


# 4. Print the results
print("Target Position (m):", target_position)
print("Target Orientation (rad):", target_orientation)
print("Computed Joint Angles (radians):", ik_angles)

# 5. Optional: Verify with Forward Kinematics (FK)
# Calculate where the computed angles actually place the end-effector
computed_position_matrix = my_chain.forward_kinematics(ik_angles)
computed_position = computed_position_matrix[:3, 3] # Extract x, y, z from transformation matrix

print("\nComputed End-effector Position (using FK check):", computed_position)
print("Difference:", np.array(target_position) - computed_position)

# 6. Optional: Plot the result (requires 'ikpy[plot]' installation)
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
my_chain.plot(ik_angles, ax, target=target_position)
plt.title("IKPy 6DoF Arm reaching target")
plt.show()
