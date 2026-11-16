from setuptools import setup

setup(
    name='perception',
    version='0.1.0',
    packages=['perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/perception']),
                ('share/perception', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='RGB-D object and surface perception with tracking.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['object_perception = perception.object_perception_node:main']},
)
