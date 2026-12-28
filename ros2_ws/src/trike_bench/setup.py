# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

from setuptools import find_packages, setup

setup(
    name="trike_bench",
    version="0.1.0",
    description="Measuring tools for the motor rig and the first leg of the triceratops robot",
    license="Apache-2.0",
    url="https://github.com/mesozoic-labs/triceratops-robot",
    packages=find_packages(exclude=["test", "test.*"]),
    python_requires=">=3.10",
    install_requires=["setuptools", "numpy", "pyserial", "pyyaml"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/trike_bench"]),
        ("share/trike_bench", ["package.xml"]),
    ],
    zip_safe=True,
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["trike_bench = trike_bench.cli:main"]},
)
