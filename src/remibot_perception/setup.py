from glob import glob
from setuptools import setup

name = "remibot_perception"
setup(
    name=name, version="0.1.0", packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", glob("launch/*.launch.py")),
        ("share/" + name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    maintainer="Remibot maintainers", maintainer_email="uyfql@student.kit.edu",
    description="Physical and simulated Remibot6 camera interfaces.",
    license="MIT",
    entry_points={"console_scripts": [
        "cameras = remibot_perception.nodes:main",
        "mounting_evaluation = remibot_perception.evaluate:main",
        "camera_probe = remibot_perception.probe:main",
        "camera_preview = remibot_perception.preview:main",
    ]},
)
