from setuptools import find_packages, setup

package_name = 'state_space_setup_assistant'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: [
        'templates/*',
        'static/css/*',
        'static/js/*.js',
        'static/js/vendor/*',
        'static/js/loaders/*',
    ]},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='rahgirrafi',
    maintainer_email='rahgirrafi@gmail.com',
    description='Web setup wizard for URDF-to-state-space control design: '
                'validate, linearize, design and benchmark controllers.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ss_setup_assistant = state_space_setup_assistant.cli:main',
        ],
    },
)
