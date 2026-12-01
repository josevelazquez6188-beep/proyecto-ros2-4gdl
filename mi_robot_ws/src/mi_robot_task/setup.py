from setuptools import find_packages, setup

package_name = 'mi_robot_task'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Estudiante',
    maintainer_email='estudiante@ejemplo.com',
    description='Cinematica inversa 4 GDL y FSM con recuperacion de fallas',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fsm_node = mi_robot_task.fsm_node:main',
        ],
    },
)
