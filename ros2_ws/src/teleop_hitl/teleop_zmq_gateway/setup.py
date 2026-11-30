# SPDX-License-Identifier: Apache-2.0
from pathlib import Path

from setuptools import find_packages, setup

package_name = "teleop_zmq_gateway"

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
]
for root in (Path("config"), Path("launch")):
    if not root.is_dir():
        continue
    for directory in sorted({p.parent for p in root.rglob("*") if p.is_file()}):
        files = [str(p) for p in sorted(directory.iterdir()) if p.is_file()]
        if files:
            data_files.append((f"share/{package_name}/{directory}", files))

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="lyy",
    maintainer_email="yy.liu.cn@outlook.com",
    description="PC↔Thor bidirectional ZMQ teleop/state gateway for HITL",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "teleop_zmq_server = teleop_zmq_gateway.gateway_server_node:main",
            "teleop_zmq_client = teleop_zmq_gateway.gateway_client_node:main",
            "camera_topic_check = teleop_zmq_gateway.camera_check_node:main",
        ],
    },
)
