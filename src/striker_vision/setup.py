from setuptools import setup

package_name = 'striker_vision'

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
    maintainer='Ye Yint Myint Aung',
    maintainer_email='noreply@example.com',
    description='Ball detection and pixel-to-field projection for the striker.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'ball_detector = striker_vision.ball_detector:main',
    ]},
)
