from setuptools import setup

package_name = 'rtk_sim_degrader'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='luyorke',
    maintainer_email='luyorke@gmail.com',
    description='Deterministic RTK degradation simulator for Gazebo quadruped testing',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'degrader_node = rtk_sim_degrader.degrader_node:main',
        ],
    },
)
