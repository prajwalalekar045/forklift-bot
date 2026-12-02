from glob import glob

from setuptools import setup

package_name = 'forklift_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Prajwal Alekar',
    maintainer_email='prajwalalekar2004@gmail.com',
    description='ArUco rack marker detection and pallet docking for the forklift robot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_detector = forklift_vision.aruco_detector:main',
            'docking = forklift_vision.docking:main',
        ],
    },
)
