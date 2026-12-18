import os
from glob import glob
from setuptools import setup

package_name = "rm_debug_ui"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={
        package_name: ["static/*"],
    },
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dong",
    maintainer_email="dong@local.dev",
    description="Zero-dependency Web debug console for RM65-6F multi-tool system.",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "debug_ui_node = rm_debug_ui.main:main",
        ],
    },
)
