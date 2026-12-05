from setuptools import setup

package_name = 'pick_place_control'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='example@example.com',
    description='Lab 3 pick and place',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'pick_and_place_server = pick_place_control.pick_and_place_server:main',
    ]},
)
