"""Simulated walking person for the Campus Heart Gazebo world (sim only, port 11321).

An animated person (Gazebo actor with the walk animation) walks back and forth between two
points until Ctrl+C. The walk is shortened to the free floor of /campus/map, so it never enters
walls or stands. Ctrl+C stops it where it is: it stays in the world as an obstacle the robot sees.

What the robot's LiDARs hit is an invisible 1.7 m x 0.44 m kinematic cylinder that moves with
the person; the animated actor on top of it is what people see in the Gazebo window. Gazebo moves
an actor only through a plugin (libtron_walker_actor.so, built by install.sh from
sim/walker_actor_plugin.cc). If the plugin is missing, the old orange cylinder is shown instead.

usage: python3 walker.py [x1 y1 x2 y2 speed]   default: across the corridor at x=-8.4
       python3 walker.py --park                 moves the person out of the world
"""

import math
from pathlib import Path
import sys
import time

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState, SpawnModel
from geometry_msgs.msg import Point, Pose, Quaternion
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray

# Kinematic, not static: Gazebo's window does not redraw a static model that is moved,
# so a parked static person stayed visible where the robot (correctly) saw nothing.
NAME = 'walking_person_k'
# The visible, animated person (never deleted either, see below).
ACTOR = 'walking_person_actor'
PLUGIN = Path(__file__).resolve().with_name('libtron_walker_actor.so')
POSE_TOPIC = '/walking_person/pose'
PARK_XY = (60.0, 60.0)
BODY_Z = 0.85  # centre of the 1.7 m collision cylinder


def body_sdf(visible):
    """SDF of the collision cylinder; it carries the orange visual only when there is no actor."""
    g = '<cylinder><radius>0.22</radius><length>1.7</length></cylinder>'
    visual = (
        '<visual name="v"><geometry>%s</geometry><material><ambient>0.9 0.5 0.1 1</ambient>'
        '<diffuse>0.9 0.5 0.1 1</diffuse></material></visual>' % g
        if visible
        else ''
    )
    return (
        '<sdf version="1.6"><model name="%s"><static>false</static><link name="l">'
        '<kinematic>true</kinematic><gravity>false</gravity><collision name="c"><geometry>%s'
        '</geometry></collision>%s</link></model></sdf>'
    ) % (NAME, g, visual)


def actor_sdf():
    """SDF of the animated person: Gazebo's stock walk.dae skin and animation, moved by our plugin."""
    return (
        '<sdf version="1.6"><actor name="%s">'
        '<skin><filename>walk.dae</filename><scale>1.0</scale></skin>'
        '<animation name="walking"><filename>walk.dae</filename><scale>1.0</scale>'
        '<interpolate_x>true</interpolate_x></animation>'
        '<plugin name="tron_walker_actor" filename="%s"/>'
        '</actor></sdf>'
    ) % (ACTOR, PLUGIN)


class Person:
    """The collision cylinder plus (when the plugin exists) the animated actor, moved together."""

    def __init__(self):
        """Connect to Gazebo's model services and the actor plugin's pose topic."""
        self.spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        self.set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        self.get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        # latched: a freshly loaded plugin still gets the last pose
        self.actor_pose = rospy.Publisher(POSE_TOPIC, Float64MultiArray, queue_size=1, latch=True)
        self.animated = PLUGIN.is_file()

    def exists(self, name=NAME):
        """Is the model already in the Gazebo world?"""
        return self.get_state(name, '').success

    def ensure_spawned(self, x, y, heading):
        """Spawn whatever is missing. Gazebo 11 can abort when a model is deleted, so the person
        is never deleted: it is reused if it already exists, and --park moves it outside the world."""
        if not self.animated:
            print(
                'Animated person not available (%s missing; run install.sh again).'
                ' Showing the orange cylinder instead.' % PLUGIN.name,
                flush=True,
            )
        if not self.exists(NAME):
            self.spawn(NAME, body_sdf(not self.animated), '', self.body_pose(x, y), 'world')
        if self.animated:
            self.publish(x, y, heading)
            if not self.exists(ACTOR):
                start = Pose(Point(x, y, 1.0), Quaternion(0, 0, 0, 1))
                self.spawn(ACTOR, actor_sdf(), '', start, 'world')

    @staticmethod
    def body_pose(x, y):
        """Upright pose of the collision cylinder at (x, y)."""
        return Pose(Point(x, y, BODY_Z), Quaternion(0, 0, 0, 1))

    def publish(self, x, y, heading):
        """Tell the actor plugin where the person is and which way it faces."""
        self.actor_pose.publish(Float64MultiArray(data=[x, y, heading]))

    def place(self, x, y, heading):
        """Move the person (collision body and actor) to (x, y), facing `heading` (rad)."""
        m = ModelState()
        m.model_name = NAME
        m.pose = self.body_pose(x, y)
        self.set_state(m)
        if self.animated:
            self.publish(x, y, heading)


def blocked(grid, x, y, clearance=0.35):
    """Is any map cell within `clearance` m of (x, y) not free (or outside the map)?"""
    info = grid.info
    r, w, h = info.resolution, info.width, info.height
    n = int(clearance / r)
    i0 = int((x - info.origin.position.x) / r)
    j0 = int((y - info.origin.position.y) / r)
    for a in range(-n, n + 1):
        for b in range(-n, n + 1):
            i, j = i0 + a, j0 + b
            if not (0 <= i < w and 0 <= j < h) or grid.data[j * w + i] != 0:
                return True
    return False


def clip(grid, xa, ya, xb, yb):
    """Shorten the walk a-b to the free floor around its middle; exits if the middle itself is blocked."""
    # from the middle of the segment walk outwards and keep the last free point in each direction
    mx, my = (xa + xb) / 2, (ya + yb) / 2
    if blocked(grid, mx, my):
        sys.exit('The middle of the walk is not on free floor; choose other points.')
    ends = []
    for ex, ey in ((xa, ya), (xb, yb)):
        steps = max(1, int(math.hypot(ex - mx, ey - my) / 0.05))
        last = (mx, my)
        for k in range(1, steps + 1):
            px, py = mx + (ex - mx) * k / steps, my + (ey - my) * k / steps
            if blocked(grid, px, py):
                break
            last = (px, py)
        ends.append(last)
    return ends[0] + ends[1]


def position_on_walk(elapsed, x1, y1, x2, y2, speed):
    """Where the person is after `elapsed` s of walking a-b-a-b..., and the direction it faces."""
    length = max(0.1, math.hypot(x2 - x1, y2 - y1))
    s = elapsed * speed % (2 * length)
    outward = s <= length
    f = (s if outward else 2 * length - s) / length
    heading = math.atan2(y2 - y1, x2 - x1) if outward else math.atan2(y1 - y2, x1 - x2)
    return x1 + f * (x2 - x1), y1 + f * (y2 - y1), heading


def park(person):
    """Move the person outside the world (it is reused next time)."""
    rospy.wait_for_service('/gazebo/set_model_state', 20)
    if not person.exists(NAME):
        print('There is no walking person in the world.', flush=True)
        return
    person.place(PARK_XY[0], PARK_XY[1], 0.0)
    time.sleep(1.0)  # let the latched pose reach the actor plugin before this process exits
    print('Person removed: moved out of the world (it is reused next time).', flush=True)


def walk(person, args):
    """Walk back and forth between the two (clipped) points until Ctrl+C."""
    x1, y1, x2, y2, speed = [float(v) for v in args] if len(args) >= 5 else [-8.4, -4.4, -8.4, 0.5, 0.6]
    rospy.wait_for_service('/gazebo/spawn_sdf_model', 20)
    grid = rospy.wait_for_message('/campus/map', OccupancyGrid, 20)
    x1, y1, x2, y2 = clip(grid, x1, y1, x2, y2)
    person.ensure_spawned(*position_on_walk(0.0, x1, y1, x2, y2, speed))
    print(
        'Walking between (%.1f, %.1f) and (%.1f, %.1f) at %.1f m/s. Ctrl+C stops it.' % (x1, y1, x2, y2, speed),
        flush=True,
    )
    t0 = time.time()
    try:
        while True:
            person.place(*position_on_walk(time.time() - t0, x1, y1, x2, y2, speed))
            time.sleep(0.05)
    except KeyboardInterrupt:
        print('Person stopped where it is; it stays an obstacle until removed.', flush=True)
    except rospy.ServiceException:
        print('Gazebo stopped responding; the walking person stopped too. Restart the simulation.')


def main(argv):
    """Entry point: `--park` or the walk arguments."""
    rospy.init_node('walking_person', anonymous=True, disable_signals=True)
    person = Person()
    if argv[:1] == ['--park']:
        park(person)
    else:
        walk(person, argv[:5])


if __name__ == '__main__':
    main(sys.argv[1:])
