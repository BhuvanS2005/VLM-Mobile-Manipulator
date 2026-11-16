from setuptools import setup

package_name = 'gazebo_environment'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Generates the configurable Gazebo lab world from a YAML layout.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'generate_world = gazebo_environment.world_generator:main',
    ]},
)
