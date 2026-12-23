from setuptools import find_packages, setup

package_name = 'aruco_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='deepak',
    maintainer_email='deepak@todo.todo',
    description='ArUco marker based robot localization for the Romi: detects markers and estimates the robot pose (x, y, theta) in the world frame.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'marker_detector = aruco_localization.marker_detector:main'
        ],
    },
)
