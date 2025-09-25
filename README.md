# Triangle-Drawing-UR10e-
This is a Python project for controlling a Universal Robots (UR) robotic arm to draw patterns based on 3D point cloud data from PLY files. The robot selects points by color, transforms them to its coordinate system, and draws triangles at each location, with optimized movement paths for efficiency.

Features
PLY File Selection: Choose from available PLY files containing 3D point cloud data.

Colour Filtering: Select points by colour (yellow, green, blue, red) using customizable color masks.

Side Selection: Choose which side (left or right) for triangle drawing orientation.

Point Transformation: Convert scanner coordinates to robot coordinates with axis swapping.

Alignment: Move the robot to alignment points for calibration.

Optimized Path: Uses a nearest-neighbor algorithm to minimize travel distance between drawing points.

Triangle Drawing: At each selected point, the robot draws a triangle with configurable orientation and size.

Visualization: Plots selected and transformed points in 3D for verification.

Requirements:
Python 3.7+
Open3D
matplotlib
numpy
scipy
URBasic (for UR robot control)
Universal Robots arm connected via network
Usage
Place your PLY files in the project folder.
Run Main.py:

python [Main.py](http://_vscodecontentref_/1)
Follow the prompts to select a PLY file, color, and side.
The robot will move to alignment points, then draw triangles at the selected colored points.
Safety
Always test with the robot in a safe environment.
Check acceleration and velocity settings before running.
Ensure the workspace is clear and the robot is properly calibrated.
Example Workflow
Select a PLY file and color.
The program filters points by color and transforms them to robot space.
The robot moves to alignment points for calibration.
The robot draws triangles at each selected point, following an optimized path.
License
This project is for educational and research use. Please check individual library licenses for third-party dependencies.

Safety
Always test with the robot in a safe environment.
Check acceleration and velocity settings before running.
Ensure the workspace is clear and the robot is properly calibrated.
Example Workflow
Select a PLY file and color.
The program filters points by color and transforms them to robot space.
The robot moves to alignment points for calibration.
The robot draws triangles at each selected point, following an optimized path.
License
This project is for educational and research use. Please check individual library licenses for third-party dependencies.

Contact:
For questions or contributions, please open an issue or pull request.
