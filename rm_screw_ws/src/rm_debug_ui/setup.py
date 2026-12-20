import os
from glob import glob
from setuptools import setup

package_name = "rm_debug_ui"


def _collect_static_files():
    pkg_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), package_name)
    static_root = os.path.join(pkg_dir, "static")
    files = []
    if os.path.isdir(static_root):
        for root, _dirs, filenames in os.walk(static_root):
            for fname in sorted(filenames):
                if fname.startswith("._") or fname == ".DS_Store":
                    continue
                full = os.path.join(root, fname)
                rel = os.path.relpath(full, pkg_dir)
                files.append(rel)
    return files


setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    package_data={
        package_name: _collect_static_files(),
    },
    include_package_data=True,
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
