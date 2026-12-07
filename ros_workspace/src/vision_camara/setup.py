from glob import glob

from setuptools import find_packages, setup

package_name = 'vision_camara'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Ficheros de lanzamiento y de configuración (parámetros de usb_cam,
        # calibración de la cámara) para poder usarlos con ros2 launch.
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ainhoa García Puebla, Xabier Unzilla',
    maintainer_email='agarciapuebla@gmail.com',
    description=(
        'Ingesta, calibración y procesamiento de imágenes con ROS 2 y OpenCV'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ingestor_imagenes = vision_camara.ingestor_imagenes:main',
            'corrector_imagenes = vision_camara.corrector_imagenes:main',
        ],
    },
)
