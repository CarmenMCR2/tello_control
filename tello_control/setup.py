from setuptools import find_packages, setup

package_name = 'tello_control'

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
    maintainer='mcr2',
    maintainer_email='cl.zazueta@hotmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'takeoff_land = tello_control.takeoff_land:main',
        'height = tello_control.height:main',
        'tello_aruco_localisation = tello_control.tello_aruco_localisation:main',
        'square = tello_control.square:main',
        'tello_aruco_localisation_4_4 = tello_control.tello_aruco_localisation_4_4:main',
        ],
    },
)
