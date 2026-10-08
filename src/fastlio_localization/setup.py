from glob import glob
from setuptools import setup

package_name = 'fastlio_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='Fixed-map building and automatic localization for FAST-LIO.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'localize_fixed_map = fastlio_localization.localizer:main',
            'build_fixed_map = fastlio_localization.build_map:main',
            'audit_fixed_map_sessions = fastlio_localization.audit_sessions:main',
        ],
    },
)
