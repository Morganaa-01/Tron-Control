# Gazebo simulation – pictures

## Campus Heart V3 world (TRON Control 1.7.1, 2026-12-19)
Made by `sim/campus_v3/make_v3_world.py` from the real TRON1 map Campus_heartV3 (18 Dec 2026):
every occupied map cell is a column as tall as the point cloud measured there (blue/teal = low
furniture, lavender = mid, sand = high, light grey = walls up to the ceiling), green = virtual walls.
World frame = map frame, the robot starts at (0, 0) where the real mapping drive started.

![Campus Heart V3 world from above](images/gazebo_v3_world.jpg)
![From the robot's start point, looking along the lane in front of the stand](images/gazebo_v3_robot_view.jpg)
![From the east end of the hall](images/gazebo_v3_from_east.jpg)

The navigation map of the same place (blue = reachable, green = virtual wall, orange = erased
people trails):

![Campus Heart V3 navigation map](images/campus_v3_nav_map.png)

## Old Campus Heart world (TRON Control 1.6.6, 2026-12-18)
Green virtual walls (the professor's request) and the animated walking person instead of the cylinder:

![Green virtual walls](images/gazebo_166_green_virtual_walls.jpg)
![Walking person](images/gazebo_166_walking_person.jpg)
