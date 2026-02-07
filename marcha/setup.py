from setuptools import find_packages, setup

package_name = 'marcha'
setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jone',
    maintainer_email='jone@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
             '01_empirica_marcha = marcha.01_empirica_marcha:main',
             '02_empirica_marcha = marcha.02_empirica_marcha:main',
             '03_empirica_marcha = marcha.03_empirica_marcha:main',
             'trote_inducido = marcha.trote:main',
             'primer_paso = marcha.marcha_comando_cgtp:main',
             'escucha_trote = marcha.escucha_trote:main',
             'tiempo=marcha.doble_time:main',
             'plotear=marcha.04_plotear:main'
        ],
    },
)


