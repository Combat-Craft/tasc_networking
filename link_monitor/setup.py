from setuptools import find_packages, setup

package_name = 'link_monitor'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ahmedtabl',
    maintainer_email='ahmedmegahed20142@gmail.com',
    description='Bad-connection early warning for the rover link',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'link_monitor = link_monitor.link_monitor:main',
        ],
    },
)
