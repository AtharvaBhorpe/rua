from glob import glob
from setuptools import setup

setup(
    name="rua_agent",
    version="0.1.0",
    packages=["rua_agent", "rua_agent.perception"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rua_agent"]),
        ("share/rua_agent", ["package.xml"]),
        ("share/rua_agent/config", glob("config/*")),
        ("share/rua_agent/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "rua = rua_agent.cli:main",
    ]},
)
