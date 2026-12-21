from glob import glob
from setuptools import setup

PKG = 'ahppa_nav'
setup(
    name=PKG,
    version='0.7.0',
    packages=[PKG],
    # ahppa_nav/core and ahppa_nav/planners are symlinks to the repository's core/ and planners/,
    # so the package runs exactly the code the simulation studies ran.
    package_data={PKG: ['core/*.py', 'planners/*.py', 'planners/ahppa/*.py', 'planners/ahppa/*.npz']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PKG]),
        ('share/' + PKG, ['package.xml']),
        ('share/' + PKG + '/launch', glob('launch/*.py')),
        ('share/' + PKG + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Abhinav Kumar',
    description='AHPPA indoor navigation for PX4',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'navigator = ahppa_nav.nodes:navigator',
        'cloud_merger = ahppa_nav.nodes:cloud_merger',
        'tf_broadcaster_360 = ahppa_nav.nodes:tf_broadcaster_360',
        'profile_nav = ahppa_nav.profile_nav:main',
        'pose_bridge = ahppa_nav.nodes:pose_bridge',
        'sim_vio = ahppa_nav.nodes:sim_vio',
    ]},
)
