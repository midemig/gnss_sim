from glob import glob

from setuptools import setup

package_name = 'gnss_sim_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Miguel Ángel de Miguel',
    maintainer_email='miguelangel.demiguel@urjc.es',
    description='ROS 2 front-end of the geometric GNSS simulator',
    license='Apache-2.0',
    entry_points={'console_scripts': ['gnss_sim_node = gnss_sim_ros.gnss_sim_node:main',
                                  'ublox_emulator = gnss_sim_ros.ublox_emulator_node:main',
                                  'ntrip_caster = gnss_sim_ros.ntrip_caster_node:main',
                                  'correction_link = gnss_sim_ros.correction_link_node:main']},
)
