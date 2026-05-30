from setuptools import find_packages, setup

package_name = 'control_node'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROV Team',
    maintainer_email='student@example.com',
    description='Mini-ROV PID control node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'controller = control_node.controller:main',
        ],
    },
)
