"""Local-only Gazebo and offline viewer commands; Python 3.8."""

import hashlib
import json
import math
from pathlib import Path
import shlex
import subprocess
import xml.etree.ElementTree as ET

SIM_MASTER = 'http://127.0.0.1:11321'
SIM_GAZEBO = 'http://127.0.0.1:11355'
CAMPUS_HEART_START = {'-x': '-12.8', '-y': '-2.3', '-Y': '0.0'}
# 1.7.1: Gazebo world made from the real Campus Heart V3 map (sim/campus_v3/make_v3_world.py).
# Its world frame is the V3 map frame, so the robot starts where the real mapping drive started.
CAMPUS_V3_WORLD = 'CampusHeart_V3.world'
CAMPUS_V3_MAP = 'campus_v3_map.yaml'
CAMPUS_V3_START = {'-x': '0.0', '-y': '0.0', '-Y': '0.0'}


def simulation_command(workspace, launch='', world=''):
    """Shell command for a local Gazebo run on ROS master port 11321: a chosen TRON1 Gazebo launch
    file, or gazebo_ros empty_world (optionally with a .world file). Paths are validated first.
    """
    workspace = Path(workspace).expanduser().resolve()
    setup = workspace / 'devel/setup.bash'
    if not setup.is_file():
        setup = workspace / 'devel_isolated/setup.bash'
    if launch and not setup.is_file():
        raise ValueError('Workspace setup.bash not found')
    if launch:
        target = Path(launch).expanduser().resolve()
        if not target.is_file() or target.suffix != '.launch' or 'gazebo' not in str(target).lower():
            raise ValueError('Choose a Gazebo .launch file')
        args = ['roslaunch', '-p', '11321', str(target)]
    else:
        args = ['roslaunch', '-p', '11321', 'gazebo_ros', 'empty_world.launch']
        if world:
            target = Path(world).expanduser().resolve()
            if not target.is_file() or target.suffix != '.world':
                raise ValueError('Choose a .world file')
            args.append('world_name:=' + str(target))
    source = 'source /opt/ros/noetic/setup.bash && '
    if setup.is_file():
        source += 'source ' + shlex.quote(str(setup)) + ' && '
    # Reset addresses after workspace setup; no robot shell environment is inherited.
    source += (
        'export ROS_MASTER_URI='
        + SIM_MASTER
        + ' ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost GAZEBO_MASTER_URI='
        + SIM_GAZEBO
        + ' ROBOT_TYPE=WF_TRON1A && '
    )
    return source + 'exec ' + shlex.join(args)


def wheelfoot_simulation_command(workspace, *, launch=None, models=None, navigation=False):
    """Launch the verified WF_TRON1B test using the installed ROS workspace."""
    setup = Path(workspace).expanduser().resolve() / 'install/setup.bash'
    if not setup.is_file():
        raise ValueError(f'Workspace install/setup.bash not found: {setup}')
    launch = launch or Path(__file__).with_name('wf_tron1b_isaaclab.launch')
    model_path = ''
    if models is not None:
        model_path = (
            f'export GAZEBO_MODEL_PATH={shlex.quote(str(models))}'
            '${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH} && '
        )
    package_path = ''
    if navigation:
        app_dir = Path(__file__).resolve().parent
        package_path = (
            f'export ROS_PACKAGE_PATH={shlex.quote(str(app_dir))}'
            '${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH} && '
        )
    command = shlex.join(['roslaunch', '-p', '11321', str(launch)])
    return (
        'source /opt/ros/noetic/setup.bash && '
        f'source {shlex.quote(str(setup))} && '
        f'export ROS_MASTER_URI={SIM_MASTER} ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost '
        'GAZEBO_MASTER_URI=http://127.0.0.1:11357 ROBOT_TYPE=WF_TRON1B RL_TYPE=isaaclab && '
        f'{model_path}{package_path}exec {command}'
    )


# 1.6.6: the professor asked for green virtual walls in Gazebo (they were red).
# Bright, slightly glowing green so they stand out from the green campus scan surface.
VIRTUAL_WALL_PREFIX = 'virtual_wall'
VIRTUAL_WALL_COLOUR = {
    'ambient': '0.0 0.85 0.15 1',
    'diffuse': '0.1 1.0 0.2 1',
    'specular': '0.1 0.1 0.1 1',
    'emissive': '0.0 0.3 0.05 1',
}


def green_virtual_walls(world, launch_dir):
    """Gazebo shows a copy of the world with the virtual walls coloured green.

    The original .world file is never changed: its SHA-256 is what the navigation checks, and
    make_campus_map.py builds the map from it. Only the <material> of models whose name starts with
    `virtual_wall` changes, so geometry, collisions (what the LiDARs see) and the map stay identical.
    The copy sits next to the original's name in `launch_dir`; model:// URIs still resolve through
    GAZEBO_MODEL_PATH. Returns the world to load: the copy, or the original if it has no virtual walls.
    """
    tree = ET.parse(str(world))
    walls = [m for m in tree.getroot().iter('model') if m.get('name', '').startswith(VIRTUAL_WALL_PREFIX)]
    if not walls:
        return world
    for model in walls:
        for visual in model.iter('visual'):
            material = visual.find('material')
            if material is None:
                material = ET.SubElement(visual, 'material')
            for child in list(material):
                material.remove(child)
            for tag, value in VIRTUAL_WALL_COLOUR.items():
                ET.SubElement(material, tag).text = value
    shown = Path(launch_dir) / (world.stem + '_green_walls.world')
    tree.write(str(shown), encoding='utf-8', xml_declaration=True)
    return shown


def campus_heart_simulation_command(workspace, world, launch_dir, *, start=None, navigation=False):
    """Reuse the installed robot launch with the Campus Heart world."""
    workspace = Path(workspace).expanduser().resolve()
    world = Path(world).expanduser().resolve()
    if not world.is_file() or world.suffix != '.world':
        raise ValueError(f'Campus Heart .world file not found: {world}')
    v3 = world.name == CAMPUS_V3_WORLD
    nav_map = None
    if v3:
        # The V3 navigation map is generated together with the world, from the same boxes.
        nav_map = world.with_name(CAMPUS_V3_MAP)
        if not nav_map.is_file():
            raise ValueError(f'Campus Heart V3 map missing next to the world: {nav_map}')
    elif navigation and hashlib.sha256(world.read_bytes()).hexdigest() != (
        '9d7e12456fb0c9a7b0781898ffb102c39a5d423978ed950a5e66a209cec82ea9'
    ):
        raise ValueError('Navigation requires the CampusHeart_nav_vilag.zip world.')

    shown_world = green_virtual_walls(world, Path(launch_dir))

    share = workspace / 'install/share'
    gazebo_source = share / 'pointfoot_gazebo/launch/empty_world.launch'
    robot_source = share / 'robot_hw/launch/pointfoot_hw_sim.launch'
    gazebo_launch = Path(launch_dir) / 'campus_gazebo.launch'
    robot_launch = Path(launch_dir) / 'campus_robot.launch'
    preset_launch = Path(launch_dir) / 'campus_wheelfoot.launch'

    for source, target, selector, attribute, value in [
        (
            gazebo_source,
            gazebo_launch,
            "./include[@file='$(find gazebo_ros)/launch/empty_world.launch']/arg[@name='world_name']",
            'value',
            str(shown_world),
        ),
        (
            robot_source,
            robot_launch,
            "./include[@file='$(find pointfoot_gazebo)/launch/empty_world.launch']",
            'file',
            str(gazebo_launch),
        ),
        (
            Path(__file__).with_name('wf_tron1b_isaaclab.launch'),
            preset_launch,
            "./include[@file='$(find robot_hw)/launch/pointfoot_hw_sim.launch']",
            'file',
            str(robot_launch),
        ),
    ]:
        root = ET.fromstring(source.read_text().replace('$(dirname)', str(source.parent)))
        node = root.find(selector)
        if node is None:
            raise ValueError(f'Unexpected launch structure: {source}')
        node.set(attribute, value)
        if source == gazebo_source and (
            navigation or start is not None or v3 or world.name == 'CampusHeart_centered_green.world'
        ):
            spawn = root.find("./node[@name='spawn_urdf'][@pkg='gazebo_ros'][@type='spawn_model']")
            if spawn is None or 'args' not in spawn.attrib:
                raise ValueError(f'Robot spawn node missing from: {source}')
            args = shlex.split(spawn.get('args'))
            coordinates = (CAMPUS_V3_START if v3 else CAMPUS_HEART_START).copy()
            if start is not None:
                coordinates.update(zip(('-x', '-y'), map(str, start)))
            for flag, coordinate in coordinates.items():
                if flag in args:
                    args[args.index(flag) + 1] = coordinate
                else:
                    args.extend([flag, coordinate])
            spawn.set('args', shlex.join(args))
        if navigation:
            for parent in root.iter():
                for child in list(parent):
                    if child.tag == 'node' and (
                        child.get('pkg') == 'rqt_robot_steering'
                        or 'rqt_robot_steering' in child.get('args', '')
                    ):
                        parent.remove(child)
            # The robot launch sets robot_description again and the last one wins: wrap both.
            description = root.find("./param[@name='robot_description']")
            if description is not None or source == gazebo_source:
                if description is None or 'command' not in description.attrib:
                    raise ValueError(f'No URDF command found in: {source}')
                command = shlex.join(['python3', str(Path(__file__).with_name('campus_nav.py')), '--urdf'])
                description.set('command', f"{command} {description.get('command')}")
            if target == preset_launch:
                include = ET.SubElement(root, 'include', file='$(find tron_control_campus)/campus_nav.launch')
                if nav_map is not None:
                    ET.SubElement(include, 'arg', name='map', value=str(nav_map))
        ET.ElementTree(root).write(target, encoding='utf-8')

    return wheelfoot_simulation_command(
        workspace,
        launch=preset_launch,
        models=world.parent / 'models',
        navigation=navigation,
    )


def read_campus_robot_position():
    """Read the simulated robot's XY from the local Gazebo ROS service."""
    script = """
import json
import rospy
from gazebo_msgs.srv import GetModelState

rospy.init_node('tron_control_start_pose', anonymous=True)
service = '/gazebo/get_model_state'
rospy.wait_for_service(service, timeout=3)
result = rospy.ServiceProxy(service, GetModelState)('point_foot_robot', 'world')
if not result.success:
    raise SystemExit(result.status_message)
print(json.dumps([result.pose.position.x, result.pose.position.y]))
"""
    command = (
        'source /opt/ros/noetic/setup.bash && '
        f'export ROS_MASTER_URI={SIM_MASTER} ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost && '
        f'exec python3 -c {shlex.quote(script)}'
    )
    x, y = json.loads(subprocess.check_output(['bash', '-c', command], text=True, timeout=6))
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError('Invalid Gazebo position')
    return x, y


WALKER_DEFAULT = (-8.4, -4.4, -8.4, 0.5, 0.6)
# Campus Heart V3: across the open floor east of the stand (map frame, x = 14 m).
WALKER_DEFAULT_V3 = (14.0, -3.0, 14.0, 6.0, 0.6)


def walker_arguments(values):
    """x1 y1 x2 y2 speed from the form; the walker itself keeps to free floor."""
    try:
        numbers = [float(str(v).strip().replace(',', '.')) for v in values]
    except ValueError:
        raise ValueError('Every walker field must be a number.')
    if len(numbers) != 5 or not all(math.isfinite(v) for v in numbers):
        raise ValueError('Every walker field must be a number.')
    *points, speed = numbers
    if not 0.1 <= speed <= 1.5:
        raise ValueError('Walking speed must be between 0.1 and 1.5 m/s.')
    if math.hypot(points[2] - points[0], points[3] - points[1]) < 0.5:
        raise ValueError('The two walker points must be at least 0.5 m apart.')
    return ['%g' % v for v in numbers]


def walker_command(script, arguments):
    """Simulated walking person on the local simulation master only."""
    return (
        'source /opt/ros/noetic/setup.bash && '
        f'export ROS_MASTER_URI={SIM_MASTER} ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost && '
        f'exec python3 -u {shlex.quote(str(script))} ' + ' '.join(shlex.quote(a) for a in arguments)
    )


def cancel_campus_navigation():
    """Ask the local campus navigation to drop its goal; False when it is not running."""
    script = """
import time
import rospy
from std_msgs.msg import Empty

rospy.init_node('tron_control_cancel', anonymous=True)
publisher = rospy.Publisher('/campus/cancel', Empty, queue_size=1)
deadline = time.monotonic() + 3
while publisher.get_num_connections() == 0 and time.monotonic() < deadline:
    time.sleep(0.05)
if publisher.get_num_connections() == 0:
    print('none')
else:
    publisher.publish(Empty())
    time.sleep(0.3)
    print('sent')
"""
    command = (
        'source /opt/ros/noetic/setup.bash && '
        f'export ROS_MASTER_URI={SIM_MASTER} ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost && '
        f'exec python3 -c {shlex.quote(script)}'
    )
    return subprocess.check_output(['bash', '-c', command], text=True, timeout=10).strip().endswith('sent')


def viewer_command(paths):
    """pcl_viewer command line for existing .pcd files (raises ValueError otherwise)."""
    paths = [str(Path(p).expanduser().resolve()) for p in paths]
    if not paths or any(not Path(p).is_file() or Path(p).suffix.lower() != '.pcd' for p in paths):
        raise ValueError('Choose existing .pcd files')
    return ['pcl_viewer'] + paths


def gazebo_launch_candidates(workspace):
    """Offer candidates for review, never silently pick a robot launch."""
    root = Path(workspace).expanduser() / 'src'
    result = []
    for p in sorted(root.rglob('*.launch')):
        if 'gazebo' not in str(p).lower():
            continue
        try:
            tree = ET.parse(p).getroot()
        except (ET.ParseError, OSError):
            continue
        if tree.tag == 'launch':
            result.append(str(p.resolve()))
    return result
