from glob import glob
from setuptools import setup

setup(
    name="cobot_camera",
    version="0.1.0",
    packages=["cobot_camera"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cobot_camera"]),
        ("share/cobot_camera", ["package.xml"]),
        ("share/cobot_camera/launch", glob("launch/*.launch.py")),
        ("share/cobot_camera/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["camera_manager = cobot_camera.manager:main"]},
)
