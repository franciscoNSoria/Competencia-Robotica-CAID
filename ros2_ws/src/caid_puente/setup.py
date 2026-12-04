from glob import glob

from setuptools import find_packages, setup

package_name = 'caid_puente'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='candela Benavides',
    maintainer_email='mcandebenavides@gmail.com',
    description='Puente entre ROS 2 y el robot real (ESP32-S3) por UDP',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'puente_s3 = caid_puente.puente_node:main',
            'carga_manual = caid_puente.carga_manual:main',
            'panel_brazo = caid_puente.panel_brazo:main',
            'brazo_sliders = caid_puente.brazo_sliders:main',
            'brazo_joystick = caid_puente.brazo_joystick:main',
            'brazo_pro = caid_puente.brazo_pro:main',
        ],
    },
)
