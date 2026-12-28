from setuptools import setup

package_name = 'forklift_load'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/load.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    extras_require={'test': ['pytest']},    # colcon test가 pytest로 실행하게 함
    maintainer='factory-arm-nav',
    maintainer_email='factory-arm-nav@users.noreply.github.com',
    description='지게차 하중: 빈차·적재·측정 불가 발행',
    license='MIT',
    entry_points={
        'console_scripts': [
            'load_node = forklift_load.load_node:main',
        ],
    },
)
