from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_opencv_demo'

setup(
    name=package_name,
    version='0.0.0',
    # ↓↓↓ インストールするパッケージ名を'src'に変更 ↓↓↓
    packages=find_packages(exclude=['src']),
    # 'package_dir'の指定は不要なので削除
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='umelab2720',
    maintainer_email='umelab2720@todo.todo',
    description='A package for floor plane detection.',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ↓↓↓ Pythonのパスを 'src.visualizer_node' に変更 ↓↓↓
            'visualizer_node = src.visualizer_node:main',
        ],
    },
)