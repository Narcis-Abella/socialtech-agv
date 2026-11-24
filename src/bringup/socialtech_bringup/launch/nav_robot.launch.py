"""Navigation on the real robot: the live localization (nav_live.launch.py: driver, FAST-LIO2, odom, scan, map_server, gn_loc, the level corrector, and the supervisor with SUPERVISOR=1) + Nav2's navigation_launch.py
(planner, controller, smoothers, behaviors, collision monitor) + the Tracer base only with base:=true (without it a goal moves nothing). Same arguments as
nav_live.launch.py plus nav2_params:=P.yaml. driver:=false sim_time:=true: the full-chain simulation (tools/nav_sim/nav_full_sim.sh).
The base's /odom topic gives Nav2 the real speed; its wheel odometry TF (50 Hz, frames renamed so they never collide with planar_odom's odom -> base_footprint)
is switched off with publish_odom_tf:=false (deps/robot/patches/tracer_ros2; nothing reads it; an image without the patch ignores the parameter and keeps publishing)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, SetParameter

HERE = os.path.dirname(os.path.realpath(__file__))
LIVE_ARGS = ("livox_config", "fastlio_params", "map", "overrides", "sensor_height", "level_qx", "level_qy", "level_qz", "level_qw")
LIVE_OVERRIDES = os.path.join(os.path.dirname(HERE), "config", "live_overrides.yaml")   # the default of `overrides` (see nav_live.launch.py)


def tablet_on():
    """The rule of socialtech_bringup/scripts/flags.sh on TABLET (ops/nav_live.sh sets it, on by default; the simulation scripts leave it unset)."""
    return os.environ.get("TABLET", "").lower() not in ("", "0", "false", "no", "off")


def include(path, condition=None, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items(), condition=condition)


def generate_launch_description():
    nav2 = get_package_share_directory("nav2_bringup")
    tracer = get_package_share_directory("tracer_base")
    return LaunchDescription([DeclareLaunchArgument(n) for n in LIVE_ARGS + ("nav2_params",) if n != "overrides"] + [DeclareLaunchArgument("overrides", default_value=LIVE_OVERRIDES), DeclareLaunchArgument("base", default_value="false"), DeclareLaunchArgument("driver", default_value="true"), DeclareLaunchArgument("sim_time", default_value="false"), DeclareLaunchArgument("viz", default_value="true"), DeclareLaunchArgument("level_corrector", default_value="false")] + [
        include(os.path.join(HERE, "nav_live.launch.py"), driver=LC("driver"), sim_time=LC("sim_time"), viz=LC("viz"), level_corrector=LC("level_corrector"), **{n: LC(n) for n in LIVE_ARGS}),
        include(os.path.join(nav2, "launch", "navigation_launch.py"), params_file=LC("nav2_params"), use_sim_time=LC("sim_time"), autostart="false", use_composition="False"),   # started by nav_start_when_localized.py
        GroupAction([SetParameter(name="publish_odom_tf", value=False),
                     include(os.path.join(tracer, "launch", "tracer_base.launch.py"), port_name="can_tracer", odom_frame="wheel_odom", base_frame="wheel_base_link")], condition=IfCondition(LC("base"))),
        # the last link before the base: the collision monitor publishes on cmd_vel_monitor (nav2_robot_overrides.yaml) and stop_gate republishes on cmd_vel unless the tablet's
        # STOP is on. With TABLET on it also stops a moving chair whose tablet_bridge went silent; without it, it only obeys an explicit stop (socialtech_tablet/README.md)
        Node(package="socialtech_tablet", executable="stop_gate.py", name="stop_gate", output="screen", respawn=True, respawn_delay=1.0,
             parameters=[{"require_alive": tablet_on(), "use_sim_time": False}]),
    ])
