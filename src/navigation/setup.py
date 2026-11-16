from setuptools import setup

setup(
    name='navigation',
    version='0.1.0',
    packages=['navigation'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/navigation']),
                ('share/navigation', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Navigation helpers: obstacle clouds, localization monitor, approach-pose client.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'obstacle_cloud = navigation.obstacle_cloud:main',
        'localization_monitor = navigation.localization_monitor:main',
        'navigation_client = navigation.navigation_client:main',
    ]},
)
