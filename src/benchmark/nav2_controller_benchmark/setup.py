from setuptools import find_packages, setup

package_name = 'nav2_controller_benchmark'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/goals_tb3_world.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='manohara',
    maintainer_email='manohara01012005@gmail.com',
    description='Repeatable goal-sequence benchmark for Nav2 controllers',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'run_benchmark = nav2_controller_benchmark.run_benchmark:main',
            'compare_results = nav2_controller_benchmark.compare:main',
        ],
    },
)
