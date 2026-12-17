"""Simulated walking person for the Campus Heart Gazebo world (sim only, port 11321).

A 1.7 m tall cylinder walks back and forth between two points until Ctrl+C.
The walk is shortened to the free floor of /campus/map, so it never enters walls or stands.
Ctrl+C stops it where it is: it stays in the world as an obstacle the robot sees.
usage: python3 walker.py [x1 y1 x2 y2 speed]   default: across the corridor at x=-8.4
       python3 walker.py --park                 moves the person out of the world
"""

import sys, math, time, rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SpawnModel, SetModelState
from geometry_msgs.msg import Pose, Point, Quaternion
from nav_msgs.msg import OccupancyGrid

from gazebo_msgs.srv import GetModelState

# Kinematic, not static: Gazebo's window does not redraw a static model that is moved,
# so a parked static person stayed visible where the robot (correctly) saw nothing.
NAME = 'walking_person_k'
PARK = Pose(Point(60.0, 60.0, 0.85), Quaternion(0, 0, 0, 1))
rospy.init_node('walking_person', anonymous=True, disable_signals=True)
spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
setm = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)


def place(pose):
    """Move the person model to `pose` in Gazebo."""
    m = ModelState()
    m.model_name = NAME
    m.pose = pose
    setm(m)


if sys.argv[1:2] == ['--park']:
    rospy.wait_for_service('/gazebo/set_model_state', 20)
    if not rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)(NAME, '').success:
        print('There is no walking person in the world.', flush=True)
        sys.exit(0)
    place(PARK)
    print('Person removed: moved out of the world (it is reused next time).', flush=True)
    sys.exit(0)

a = [float(v) for v in sys.argv[1:6]] if len(sys.argv) >= 6 else [-8.4, -4.4, -8.4, 0.5, 0.6]
x1, y1, x2, y2, speed = a
rospy.wait_for_service('/gazebo/spawn_sdf_model', 20)
grid = rospy.wait_for_message('/campus/map', OccupancyGrid, 20)
R, OX, OY, W, H = (
    grid.info.resolution,
    grid.info.origin.position.x,
    grid.info.origin.position.y,
    grid.info.width,
    grid.info.height,
)


def blocked(x, y, clearance=0.35):
    """Is any map cell within `clearance` m of (x, y) not free (or outside the map)?"""
    n = int(clearance / R)
    i0, j0 = int((x - OX) / R), int((y - OY) / R)
    for a in range(-n, n + 1):
        for b in range(-n, n + 1):
            i, j = i0 + a, j0 + b
            if not (0 <= i < W and 0 <= j < H) or grid.data[j * W + i] != 0:
                return True
    return False


def clip(xa, ya, xb, yb):
    # from the middle of the segment walk outwards and keep the last free point in each direction
    """Shorten the walk a-b to the free floor around its middle; exits if the middle itself is blocked."""
    mx, my = (xa + xb) / 2, (ya + yb) / 2
    if blocked(mx, my):
        sys.exit('The middle of the walk is not on free floor; choose other points.')
    ends = []
    for ex, ey in ((xa, ya), (xb, yb)):
        steps = max(1, int(math.hypot(ex - mx, ey - my) / 0.05))
        last = (mx, my)
        for k in range(1, steps + 1):
            px, py = mx + (ex - mx) * k / steps, my + (ey - my) * k / steps
            if blocked(px, py):
                break
            last = (px, py)
        ends.append(last)
    return ends[0] + ends[1]


x1, y1, x2, y2 = clip(x1, y1, x2, y2)
g = '<cylinder><radius>0.22</radius><length>1.7</length></cylinder>'
sdf = (
    '<sdf version="1.6"><model name="%s"><static>false</static><link name="l">'
    '<kinematic>true</kinematic><gravity>false</gravity><collision name="c"><geometry>%s'
    '</geometry></collision><visual name="v"><geometry>%s</geometry><material><ambient>0.9 0.5 0.1 1</ambient>'
    '<diffuse>0.9 0.5 0.1 1</diffuse></material></visual></link></model></sdf>'
) % (NAME, g, g)
# Gazebo 11 can abort when a model is deleted, so the person is never deleted:
# it is reused if it already exists, and --park moves it outside the world.
exists = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)(NAME, '').success
if not exists:
    spawn(NAME, sdf, '', Pose(Point(x1, y1, 0.85), Quaternion(0, 0, 0, 1)), 'world')
length = max(0.1, math.hypot(x2 - x1, y2 - y1))
print(
    'Walking between (%.1f, %.1f) and (%.1f, %.1f) at %.1f m/s. Ctrl+C stops it.' % (x1, y1, x2, y2, speed),
    flush=True,
)
t0 = time.time()
try:
    while True:
        s = (time.time() - t0) * speed % (2 * length)
        f = (s if s <= length else 2 * length - s) / length
        place(Pose(Point(x1 + f * (x2 - x1), y1 + f * (y2 - y1), 0.85), Quaternion(0, 0, 0, 1)))
        time.sleep(0.05)
except KeyboardInterrupt:
    print('Person stopped where it is; it stays an obstacle until removed.', flush=True)
except rospy.ServiceException:
    print('Gazebo stopped responding; the walking person stopped too. Restart the simulation.')
