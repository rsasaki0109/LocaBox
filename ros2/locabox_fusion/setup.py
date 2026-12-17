from setuptools import setup

package_name = "locabox_fusion"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/rtk_slam.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="LocaBox GNSS + odometry fusion node",
    license="MIT",
    entry_points={"console_scripts": ["gnss_odom_fusion = locabox_fusion.node:main"]},
)
