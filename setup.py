from setuptools import setup, find_packages

package_name = 'python_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    package_data={
        package_name: ['*.py'],
        'Lcm_Struct': ['*.py'],
        'python_pkg':["toml/*toml"]
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools',
                      'cv_bridge',
                      'pyzbar'
                      ],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'python_node = python_pkg.python_node:main',
            'python_main = python_pkg.main:main',
            'custom_gait = python_pkg.customized_gait.main:main'
        ],
    },
)
