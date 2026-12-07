from setuptools import find_packages, setup

package_name = "inchworm_planner"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="space-inchworm-7dof maintainers",
    maintainer_email="dev@space-inchworm.local",
    description="IK and gait planners: M1 (DLS), M2 (manipulability null-space), M3 (reaction-aware QP + 3D truss gait).",
    license="MIT",
    extras_require={"test": ["pytest"]},
)
