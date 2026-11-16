from setuptools import setup

setup(
    name='task_verification',
    version='0.1.0',
    packages=['task_verification'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/task_verification']),
                ('share/task_verification', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Task consistency verification (object, destination, identity) against live perception.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['task_verifier = task_verification.task_verifier_node:main']},
)
