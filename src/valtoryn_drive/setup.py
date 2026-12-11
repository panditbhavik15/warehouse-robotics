from setuptools import find_packages, setup

package_name = "valtoryn_drive"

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
    extras_require={
        # Optional: required only for the physical socketcan bus.
        # The virtual bus (HIL/sim/tests) needs nothing extra.
        "socketcan": ["python-can>=4.2,<5.0"],
    },
    entry_points={
        "console_scripts": [
            "valtoryn-drive-daemon = valtoryn_drive.daemon_cli:main",
        ],
    },
    zip_safe=True,
    maintainer="Ram Bhogesara",
    maintainer_email="bhogesara.ram23@gmail.com",
    description="Valtoryn drive layer: CiA 402/CANopen codec, virtual drives, and drive daemon.",
    license="Apache-2.0",
    tests_require=["pytest"],
)
