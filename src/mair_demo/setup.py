from setuptools import setup

package_name = "mair_demo"

setup(
    name=package_name,
    version="0.0.1",

    packages=[package_name],

    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),
        (
            "share/" + package_name,
            ["package.xml"]
        ),
        (
            "share/" + package_name + "/config",
            ["config/route.json"]
        ),
    ],

    install_requires=["setuptools"],
    zip_safe=True,

    maintainer="Jim Chen",
    maintainer_email="jimchen080117@gmail.com",
    description="Small scale test for MFly's flight system code at MAir",
    license="TODO",

    entry_points={
        "console_scripts": [
            "telemetry_node = mair_demo.telemetry_node:main",
            "mission_node = mair_demo.mission_node:main",
            "payload_node = mair_demo.payload_node:main",
        ],
    },
)