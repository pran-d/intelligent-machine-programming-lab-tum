from setuptools import setup

package_name = 'simple_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Group 3 – Pranav Debbad, Kanish Thiagarajan, Ege Palamutlu',
    maintainer_email='user@example.com',
    description='Perception pipeline for task-board detection and button localisation (IMPL Assignment 3)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rectangle_detector = simple_perception.rectangle_detector:main',
            'board_fov_monitor = simple_perception.board_fov_monitor:main',
        ],
    },
)
