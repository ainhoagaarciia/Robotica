from setuptools import find_packages, setup

package_name = 'practica1_cinematica'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ainhoa Garcia Puebla, Xabier Unzilla Higuero',
    maintainer_email='agarciapuebla@gmail.com',
    description=(
        'Captura de posicion, velocidad y aceleracion articular del UR3e '
        'en trayectorias Joint, Lineal y Circular.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'capturar_trayectorias = practica1_cinematica.capturar_trayectorias:main',
            'analizar_trayectorias = practica1_cinematica.analizar_trayectorias:main',
        ],
    },
)
