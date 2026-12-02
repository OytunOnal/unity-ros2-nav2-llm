from setuptools import find_packages, setup

package_name = 'simlab_agent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Oytun Onal',
    maintainer_email='7439893+OytunOnal@users.noreply.github.com',
    description=('Natural-language commands for the SimLab robot: '
                 'an LLM picks a named place, Nav2 drives there'),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ask = simlab_agent.agent:ask',
            'compare_map = simlab_agent.compare_map:main',
            'make_places = simlab_agent.places:main',
            'evaluate = simlab_agent.evaluate:main',
            'serve = simlab_agent.server:main',
        ],
    },
)
