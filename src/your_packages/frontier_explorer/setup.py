from setuptools import find_packages, setup

package_name = 'frontier_explorer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/nav2_params.yaml']),
    ],
    install_requires=[
        'setuptools',
        'scikit-learn',
        'scipy'
    ],
    zip_safe=True,
    maintainer='pratik',
    maintainer_email='pratikapte2911@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'frontier_explorer=frontier_explorer.frontier_explorer:main',
            'multi_front_exp=frontier_explorer.multi_front_exp:main'
        ],
    },
)
