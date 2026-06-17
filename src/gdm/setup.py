from setuptools import find_packages, setup

package_name = 'gdm'

setup(
    name=package_name,
    version='0.0.0',
    packages=['quick_gdm'],  # <-- Points to your inner folder name
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='try',
    maintainer_email='try@todo.todo',
    description='Real-time Kernel DM+V mapping',
    license='GPL',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gdm_node = quick_gdm.gdm_node:main'  # <-- InnerFolder.File:Function
        ],
    },
)