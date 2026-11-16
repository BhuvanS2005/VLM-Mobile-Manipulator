from setuptools import setup

setup(
    name='user_interface',
    version='0.1.0',
    packages=['user_interface'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/user_interface']),
                ('share/user_interface', ['package.xml']),
                ('share/user_interface/web', ['web/index.html', 'web/style.css', 'web/app.js', 'web/voice.js'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='FastAPI/WebSocket bridge between the website and ROS 2.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['web_bridge = user_interface.web_bridge:main']},
)
