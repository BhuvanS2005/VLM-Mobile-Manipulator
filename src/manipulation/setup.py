from setuptools import setup

setup(
    name='manipulation',
    version='0.1.0',
    packages=['manipulation'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/manipulation']),
                ('share/manipulation', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Grasp/place pipeline with planar IK and MoveIt 2.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['grasp_server = manipulation.grasp_server:main']},
)
