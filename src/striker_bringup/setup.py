from glob import glob

from setuptools import setup

package_name = 'striker_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ye Yint Myint Aung',
    maintainer_email='noreply@example.com',
    description='Launch file and parameters for the striker demo.',
    license='MIT',
)
