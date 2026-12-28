# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

from setuptools import find_packages, setup

setup(
    name="trike_motion",
    version="0.1.0",
    description="Slow test motions for one leg of the triceratops robot",
    license="Apache-2.0",
    url="https://github.com/mesozoic-labs/triceratops-robot",
    packages=find_packages(exclude=["test", "test.*"]),
    python_requires=">=3.10",
    install_requires=["setuptools"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/trike_motion"]),
        ("share/trike_motion", ["package.xml"]),
    ],
    zip_safe=True,
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["move = trike_motion.move:main"]},
)
