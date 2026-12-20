from setuptools import setup

setup(
    name="smoothie_host",
    version="0.1.0",
    packages=["smoothie_host"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/smoothie_host"]),
        ("share/smoothie_host", ["package.xml"]),
        ("share/smoothie_host/launch", ["launch/agent_and_actions.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="GPL-3.0-or-later",
    entry_points={"console_scripts": [
        "smoothie_host = smoothie_host.node:cli",
        "smoothie_actions = smoothie_host.node:actions",
        "smoothie_trajectory = smoothie_host.node:trajectory_server",
    ]},
)
