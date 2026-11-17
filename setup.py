from glob import glob

from setuptools import setup

package_name = 'fxt_asmc_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mayet',
    maintainer_email='mayetbekele22@gmail.com',
    description='FxT-ASMC trajectory tracking for TurtleBot3 Burger',
    license='MIT',
    entry_points={
        'console_scripts': [
            'step_test = fxt_asmc_controller.step_test:main',
            'fxt_controller = fxt_asmc_controller.controller_node:main',
            'plot_results = fxt_asmc_controller.plot_results:main',
            'disturbance = fxt_asmc_controller.disturbance_node:main',
            'compare_runs = fxt_asmc_controller.compare_runs:main',
        ],
    },
)
