from setuptools import setup

setup(
    name='language_understanding',
    version='0.1.0',
    packages=['language_understanding'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/language_understanding']),
                ('share/language_understanding', ['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhuvan_s',
    maintainer_email='megbhu2005@gmail.com',
    description='Natural-language command to schema-validated JSON task via Ollama (Qwen2.5-VL).',
    license='Apache-2.0',
    entry_points={'console_scripts': ['command_parser = language_understanding.command_parser_node:main']},
)
