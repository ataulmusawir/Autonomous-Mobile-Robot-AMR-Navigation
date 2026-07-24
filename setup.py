from setuptools import setup
import os
from glob import glob

package_name = 'amr_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ata Ul Musawir',
    maintainer_email='ata.musawir@giki.edu.pk',
    description='AMR Navigation Stack with A* and EKF Fusion',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'a_star_planner = amr_navigation.a_star_planner:main',
            'dynamic_avoidance = amr_navigation.dynamic_avoidance:main',
        ],
    },
)
