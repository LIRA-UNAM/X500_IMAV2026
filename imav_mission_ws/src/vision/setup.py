from setuptools import find_packages, setup

package_name = 'vision'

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
    maintainer='quique',
    maintainer_email='enriquemedranorabak@hotmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'detector = vision.detector:main',
            'aruco_detector = vision.aruco_detector:main',
            'yaml_coord = vision.yaml_coord:main',
            'camera_calibration = vision.camera_calibration:main',
            'aruco_mcl = vision.aruco_mcl:main',

        ],
    },
)
