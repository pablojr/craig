from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'inmoov_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pablo',
    maintainer_email='pablo@example.com',
    description='Vision perception node for InMoov robot (YOLO tracking + Ollama VLM query).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'inmoov_perception_node = inmoov_perception.inmoov_perception_node:main',
        ],
    },
)
