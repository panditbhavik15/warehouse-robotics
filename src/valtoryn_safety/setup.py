from setuptools import find_packages, setup

package_name = "valtoryn_safety"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    python_requires=">=3.10",
    entry_points={
        "console_scripts": [
            "valtoryn-safety-monitor = valtoryn_safety.safety_monitor_node:main",
            "valtoryn-safety-gate = valtoryn_safety.safety_gate_consumer_node:main",
            "valtoryn-sim-safety-status = valtoryn_safety.sim_safety_status_node:main",
        ],
    },
    zip_safe=True,
    maintainer="Ram Bhogesara",
    maintainer_email="bhogesara.ram23@gmail.com",
    description="Valtoryn safety-domain read-only interface (Phase 5, HA-6 software side).",
    license="Apache-2.0",
    tests_require=["pytest"],
)
