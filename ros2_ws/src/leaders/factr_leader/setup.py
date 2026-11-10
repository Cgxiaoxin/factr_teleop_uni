# SPDX-License-Identifier: Apache-2.0
from pathlib import Path
from setuptools import find_packages, setup

package_name = "factr_leader"
data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml", "LICENSE", "README.md", "THIRD_PARTY_NOTICES.md"]),
    ("share/" + package_name + "/hook", ["env-hooks/sync_monitor.bash"]),
]
for root in (Path("config"), Path("launch")):
    for directory in sorted({p.parent for p in root.rglob("*") if p.is_file() and p.suffix in (".py", ".yaml", ".xml", ".md")}):
        data_files.append(("share/" + package_name + "/" + str(directory),
                           [str(p) for p in sorted(directory.iterdir()) if p.is_file() and p.suffix in (".py", ".yaml", ".xml", ".md")]))
setup(name=package_name, version="0.1.0", packages=find_packages(exclude=("test",)),
      data_files=data_files, install_requires=["setuptools"], zip_safe=True,
      maintainer="lyy", maintainer_email="yy.liu.cn@outlook.com",
      description="FACTR M6 leader control independent of follower brand",
      license="Apache-2.0", tests_require=["pytest"],
      entry_points={"console_scripts": [
          "factr_leader_driver = factr_leader.ros_driver:main",
          "factr_readonly_check = factr_leader.readonly_check:main",
          "factr_low_current_check = factr_leader.low_current_check:main",
          "factr_sync_trial = factr_leader.sync_trial:main",
          "factr_teleop_trial = factr_leader.teleop_trial:main",
      ]})
