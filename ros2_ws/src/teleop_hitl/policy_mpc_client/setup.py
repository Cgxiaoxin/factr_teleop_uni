# SPDX-License-Identifier: Apache-2.0
from setuptools import find_packages, setup

package_name = "policy_mpc_client"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="lyy",
    maintainer_email="yy.liu.cn@outlook.com",
    description="HITL policy MPC client (Thor-side ZMQ/RTC)",
    license="Apache-2.0",
    tests_require=["pytest"],
)