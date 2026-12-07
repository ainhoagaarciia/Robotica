"""Lanzamiento de la cámara USB junto al nodo que corrige su distorsión."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Reutiliza el launch de usb_cam y añade el corrector de imágenes."""
    launch_usb_cam = os.path.join(
        get_package_share_directory('vision_camara'),
        'launch',
        'usb_cam.launch.py',
    )

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_usb_cam)),
        Node(
            package='vision_camara',
            executable='corrector_imagenes',
            name='corrector_imagenes',
            output='screen',
        ),
    ])
