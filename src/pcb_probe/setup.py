import os
from glob import glob

from setuptools import setup

package_name = "pcb_probe"


def data_tree(dst_root, src_root):
    """把 src_root 下所有檔案依目錄結構安裝到 share/<pkg>/<dst_root>。"""
    out = []
    for dirpath, _, files in os.walk(src_root):
        if not files:
            continue
        rel = os.path.relpath(dirpath, src_root)
        dst = os.path.join("share", package_name, dst_root, rel) if rel != "." else \
            os.path.join("share", package_name, dst_root)
        out.append((dst, [os.path.join(dirpath, f) for f in files]))
    return out


setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        *data_tree("config", "config"),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="zen",
    maintainer_email="zen@piper-ws.local",
    description="PCB 單測點探針任務（虛擬 mock）",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "probe_task = pcb_probe.cli:main",
        ],
    },
)
