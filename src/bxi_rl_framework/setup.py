from setuptools import find_packages, setup

package_name = "bxi_rl_framework"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    package_data={package_name: ["py.typed"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BXI Team",
    maintainer_email="bxi@bxirobotics.com",
    description="Robot-agnostic RL control framework, Mod API 4.0, and resident lifecycle manager",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "bxi_rl_manager = bxi_rl_framework.rl_manager:main",
        ],
    },
)
