from setuptools import find_packages, setup

package_name = 'as5047p_encoder'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/encoder.launch.py',
            'launch/encoder_sim.launch.py',
        ]),
    ],
    install_requires=['setuptools', 'spidev'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu@email.com',
    description='Nodo ROS2 Humble para encoder magnetico AS5047P via SPI',
    license='MIT',
    entry_points={
        'console_scripts': [
            # Nodo real (requiere hardware SPI)
            'encoder_node     = as5047p_encoder.encoder_node:main',
            # Nodo simulado (sin hardware)
            'encoder_sim_node = as5047p_encoder.encoder_sim_node:main',
        ],
    },
)
