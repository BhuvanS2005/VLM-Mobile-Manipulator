from setuptools import setup

setup(
    name='robot_control',
    version='0.1.0',
    packages=['robot_control'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/robot_control']),
                ('share/robot_control', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Robot control helpers (named arm postures, safety).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['arm_posture = robot_control.arm_posture:main']},
)
