from setuptools import find_packages, setup

package_name = 'roarm_apps'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dimitri',
    maintainer_email='dimitri.kasper@fhnw.ch',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'greifen = roarm_apps.greifen:main',
            'pick_place = roarm_apps.pick_place:main',
        ],
    },
)
