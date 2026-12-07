"""Launch RViz with the AMR model and synthetic joint states."""

import ctypes as ct
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


class XClientMessage(ct.Structure):
    """Xlib client message carrying an EWMH window-state request."""

    _fields_ = [
        ('type', ct.c_int), ('serial', ct.c_ulong), ('send_event', ct.c_int),
        ('display', ct.c_void_p), ('window', ct.c_ulong), ('message_type', ct.c_ulong),
        ('format', ct.c_int), ('data', ct.c_long * 5),
    ]


def maximize_x11(pid):
    """Request maximize for this RViz process on an EWMH-capable X11 desktop."""
    if not os.environ.get('DISPLAY') or not shutil.which('xprop'):
        return
    try:
        x11 = ct.CDLL('libX11.so.6')
    except OSError:
        return

    # XSendEvent expects a union of 24 longs, not just the client-message member.
    class XEvent(ct.Union):
        _fields_ = [('message', XClientMessage), ('padding', ct.c_long * 24)]

    x11.XOpenDisplay.argtypes = [ct.c_char_p]
    x11.XOpenDisplay.restype = ct.c_void_p
    x11.XDefaultRootWindow.argtypes = [ct.c_void_p]
    x11.XDefaultRootWindow.restype = ct.c_ulong
    x11.XInternAtom.argtypes = [ct.c_void_p, ct.c_char_p, ct.c_int]
    x11.XInternAtom.restype = ct.c_ulong
    x11.XSendEvent.argtypes = [ct.c_void_p, ct.c_ulong, ct.c_int, ct.c_long, ct.POINTER(XEvent)]
    x11.XSync.argtypes = [ct.c_void_p, ct.c_int]
    x11.XCloseDisplay.argtypes = [ct.c_void_p]
    display = x11.XOpenDisplay(None)
    if not display:
        return
    try:
        supported = subprocess.check_output(['xprop', '-root', '_NET_SUPPORTED'], text=True)
        if '_NET_WM_STATE_MAXIMIZED_VERT' not in supported or '_NET_WM_STATE_MAXIMIZED_HORZ' not in supported:
            return
        root = x11.XDefaultRootWindow(display)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            clients = subprocess.check_output(['xprop', '-root', '_NET_CLIENT_LIST'], text=True)
            for window in re.findall(r'0x[0-9a-fA-F]+', clients):
                props = subprocess.run(
                    ['xprop', '-id', window, '_NET_WM_PID', '_NET_WM_NAME'],
                    capture_output=True, text=True, check=False,
                ).stdout
                if not re.search(rf'^_NET_WM_PID\(CARDINAL\) = {pid}$', props, re.M):
                    continue
                if '/amr.rviz - RViz' not in props:
                    continue
                event = XEvent()
                event.message = XClientMessage(
                    33, 0, 1, display, int(window, 16),
                    x11.XInternAtom(display, b'_NET_WM_STATE', 0), 32,
                    (ct.c_long * 5)(
                        1, x11.XInternAtom(display, b'_NET_WM_STATE_MAXIMIZED_VERT', 0),
                        x11.XInternAtom(display, b'_NET_WM_STATE_MAXIMIZED_HORZ', 0), 1, 0,
                    ),
                )
                # SubstructureNotifyMask | SubstructureRedirectMask on the root.
                x11.XSendEvent(display, root, 0, (1 << 19) | (1 << 20), ct.byref(event))
                x11.XSync(display, 0)
                return
            time.sleep(0.2)
    except (OSError, subprocess.CalledProcessError):
        return
    finally:
        x11.XCloseDisplay(display)


def rviz_material_groups(description):
    """Group secondary colors into display-only fixed links for RViz Humble."""
    robot = ET.fromstring(description)
    for link in robot.findall('link'):
        visuals = link.findall('visual')
        if len(visuals) < 2:
            continue
        groups = {}
        for visual in visuals:
            material = visual.find('material')
            name = material.get('name') if material is not None else None
            groups.setdefault(name, []).append(visual)
        # Humble applies the first visual material to every visual in a link.
        for index, secondary in enumerate(list(groups.values())[1:], start=1):
            name = f"{link.get('name')}_rviz_material_{index}"
            visual_link = ET.SubElement(robot, 'link', {'name': name})
            for visual in secondary:
                link.remove(visual)
                visual_link.append(visual)
            joint = ET.SubElement(robot, 'joint', {'name': f'{name}_joint', 'type': 'fixed'})
            ET.SubElement(joint, 'parent', {'link': link.get('name')})
            ET.SubElement(joint, 'child', {'link': name})
    return ET.tostring(robot, encoding='unicode')


def display_nodes(context, share):
    """Expand the installed Xacro with the selected display options."""
    options = {
        name: LaunchConfiguration(name).perform(context)
        for name in ('params_file', 'enable_loading_rack', 'transparent')
    }
    robot_description = xacro.process_file(
        str(share / 'urdf' / 'amr.urdf.xacro'), mappings=options
    ).toxml()
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(share / 'rviz' / 'amr.rviz')],
        output='screen',
    )
    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': rviz_material_groups(robot_description)}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='screen',
        ),
    ]
    if LaunchConfiguration('maximize').perform(context) == 'true':
        actions.append(RegisterEventHandler(OnProcessStart(
            target_action=rviz,
            on_start=lambda event, _: [ExecuteProcess(
                cmd=[sys.executable, str(Path(__file__).resolve()), str(event.pid)],
                name='maximize_rviz',
            )],
        )))
    actions.append(rviz)
    return actions


def generate_launch_description():
    """Declare model options and start the display nodes."""
    share = Path(get_package_share_directory('amr_description'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=str(share / 'config' / 'robot_parameters.yaml'),
            description='Absolute path to the robot model YAML.',
        ),
        DeclareLaunchArgument(
            'enable_loading_rack', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'transparent', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'maximize', default_value='true', choices=['true', 'false'],
            description='Request a maximized RViz window on supported X11 desktops.',
        ),
        OpaqueFunction(function=display_nodes, args=[share]),
    ])


if __name__ == '__main__':
    maximize_x11(int(sys.argv[1]))
