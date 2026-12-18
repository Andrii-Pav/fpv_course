from glob import glob

from setuptools import find_packages, setup

package_name = "fpv_course"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Andrii Pavliuk",
    maintainer_email="andriipavliuk2006@gmail.com",
    description="Автономний політ БПЛА в лабіринті, варіант 14",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "flight_test = fpv_course.main:main",
            "mission = fpv_course.mission_node:main",
            "obstacle = fpv_course.obstacle_node:main",
        ],
    },
)
