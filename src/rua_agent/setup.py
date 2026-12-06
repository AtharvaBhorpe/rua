import os
from glob import glob
from setuptools import setup

setup(
    name="rua_agent",
    version="0.1.0",
    packages=["rua_agent", "rua_agent.perception"],
    package_data={"rua_agent": ["vendor/**/*"]},   # NormaCore's Station client: not packages of ours, it imports itself by absolute paths
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rua_agent"]),
        ("share/rua_agent", ["package.xml"]),
        ("share/rua_agent/config", [f for f in glob("config/*") if os.path.isfile(f)]),
        ("share/rua_agent/config/lidar", glob("config/lidar/*")),   # lidar.py reads its background next to the harness config
        ("share/rua_agent/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "rua = rua_agent.cli:main",
        "station_bridge = rua_agent.station_bridge:main",
    ]},
)
