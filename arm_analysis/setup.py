from setuptools import find_packages, setup

package_name = 'arm_analysis'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'matplotlib', 'PyYAML'],
    zip_safe=True,
    maintainer='Gokay Sarac',
    maintainer_email='200196513+gokaysarac@users.noreply.github.com',
    description='rosbag2 evaluation, metrics and plots for arm experiments',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'experiment_runner = arm_analysis.experiment_runner:main',
            'analyze_experiments = arm_analysis.analyze:main',
            'analyze_pil = arm_analysis.pil:main',
            'animate_run = arm_analysis.animate:main',
        ],
    },
)
