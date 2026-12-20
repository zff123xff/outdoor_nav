from setuptools import setup

setup(
    name='nav_coordination', version='0.1.0',
    packages=['nav_coordination'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/nav_coordination']),
        ('share/nav_coordination', ['package.xml']),
        ('share/nav_coordination/launch', ['launch/coordination.launch.py']),
        ('share/nav_coordination/config', ['config/gps_health.yaml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='outdoor_nav', maintainer_email='todo@example.com',
    description='Localization readiness, exclusive task lease and navigation velocity gate',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'localization_readiness = nav_coordination.readiness:main',
        'task_coordinator_v2 = nav_coordination.coordinator:main',
        'navigation_velocity_gate = nav_coordination.velocity_gate:main',
    ]},
)
