from setuptools import setup
import os
from glob import glob

package_name = 'colour_sorting_description'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),  # ← NEW
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divya',
    maintainer_email='divya@todo.todo',
    description='Colour sorting robot description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
