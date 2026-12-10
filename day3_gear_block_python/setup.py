from setuptools import find_packages, setup

package_name = 'rokey'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='D_3',
    maintainer_email='mail@mail.com',
    description='D_3 team Day 3 ROS 2 gear and block homework',
    license='MIT',
    entry_points={
        'console_scripts': [
            'grip_test = rokey.grip_test:main',
            'D_3_drl_block_pick_n_place = rokey.D_3_drl_block_pick_n_place:main',
            'D_3_drl_sun_gear = rokey.D_3_drl_sun_gear:main',
        ],
    },
)
