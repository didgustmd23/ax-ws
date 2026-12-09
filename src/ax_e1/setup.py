from setuptools import setup


setup(
    name='ax_e1',
    version='0.1.0',
    packages=['ax_e1'],
    package_dir={'ax_e1': '.'},
    package_data={'ax_e1': ['PROMPT.md', 'plan_draft.schema.json']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ax_e1']),
        ('share/ax_e1', ['package.xml']),
    ],
    install_requires=['setuptools', 'jsonschema'],
    entry_points={'console_scripts': [
        'central_planner = ax_e1.central_planner:main',
        'robot_advisory = ax_e1.robot_advisory:main',
    ]},
)
