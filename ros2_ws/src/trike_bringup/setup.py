# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

from setuptools import find_packages, setup

setup(
    name="trike_bringup",
    version="0.1.0",
    description="Starts the triceratops robot, or one leg of it",
    license="Apache-2.0",
    url="https://github.com/mesozoic-labs/triceratops-robot",
    packages=find_packages(exclude=["test", "test.*"]),
    python_requires=">=3.10",
    install_requires=["setuptools"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/trike_bringup"]),
        ("share/trike_bringup", ["package.xml"]),
        ("share/trike_bringup/launch", ["launch/robot.launch.py"]),
        ("share/trike_bringup/config", ["config/leg.yaml", "config/robot.yaml"]),
    ],
    zip_safe=True,
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["operator = trike_bringup.operator:main"]},
)
