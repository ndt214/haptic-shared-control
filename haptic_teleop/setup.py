from setuptools import setup
from glob import glob

pkg = 'haptic_teleop'
setup(
    name=pkg,
    version='0.4.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/launch', glob('launch/*.py')),
        ('share/' + pkg + '/config', glob('config/*.yaml')),
        ('share/' + pkg + '/urdf', glob('urdf/*.urdf')),
        ('share/' + pkg + '/worlds', glob('worlds/*.world')),
        ('share/' + pkg + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'teleop_node = haptic_teleop.teleop_node:main',
    ]},
)
