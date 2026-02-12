from setuptools import find_packages, setup

package_name = 'turtle_move'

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
    maintainer='weisu',
    maintainer_email='weisu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "turtle = turtle_move.run1:main",
            "turtle2 = turtle_move.run2:main",
            "turtle3 = turtle_move.run3:main",
            "turtle4 = turtle_move.sum:main",
        ],
    },
)
