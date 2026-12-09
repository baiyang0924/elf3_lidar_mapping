from glob import glob
from setuptools import setup

setup(
    name="elf3_map",
    version="0.1.0",
    packages=["elf3_map"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/elf3_map"]),
        ("share/elf3_map", ["package.xml"]),
        ("share/elf3_map/launch", glob("launch/*.launch.py")),
        ("share/elf3_map/config", glob("config/*.yaml") + glob("config/*.rviz")),
        ("share/elf3_map/web", glob("web/*.html")),
    ],
    entry_points={
        "console_scripts": [
            "filter = elf3_map.filter_node:main",
            "mapper = elf3_map.mapping_node:main",
            "operator = elf3_map.operator_node:main",
            "fixture = elf3_map.fixture_node:main",
            "frontier_bridge = elf3_map.frontier_bridge:main",
        ]
    },
)
