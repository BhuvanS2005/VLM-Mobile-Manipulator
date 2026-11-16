from setuptools import setup

setup(
    name='task_planning',
    version='0.1.0',
    packages=['task_planning'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/task_planning']),
                ('share/task_planning', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Task state machine and executor (only node allowed to issue motion goals).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['task_executor = task_planning.task_executor_node:main']},
)
