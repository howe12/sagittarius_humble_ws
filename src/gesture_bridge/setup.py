from setuptools import setup

package_name = 'gesture_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/emotion_gesture_map.yaml']),
        ('share/' + package_name + '/launch', ['launch/bridge.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leo',
    maintainer_email='leo@example.com',
    description='Bridge node for mapping agent gestures to robot gestures',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gesture_bridge_node = gesture_bridge.node:main',
        ],
    },
)
