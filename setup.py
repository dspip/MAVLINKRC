"""Setup script for MAVLINK2RC."""

from setuptools import setup, find_packages

with open("README.md", "r", encoding="utf-8") as f:
    long_description = f.read()

with open("requirements.txt", "r", encoding="utf-8") as f:
    requirements = [
        line.strip() for line in f 
        if line.strip() and not line.startswith("#")
    ]

setup(
    name="mavlink2rc",
    version="0.1.0",
    author="DSPip Robotics",
    description="Virtual Autopilot middleware bridging QGroundControl to proprietary robotic hardware",
    long_description=long_description,
    long_description_content_type="text/markdown",
    url="https://github.com/dspip/MAVLINK-RC",
    packages=find_packages(),
    package_dir={"": "."},
    python_requires=">=3.8",
    install_requires=requirements,
    entry_points={
        "console_scripts": [
            "mavlink2rc=src.main:run",
        ],
    },
    classifiers=[
        "Development Status :: 3 - Alpha",
        "Intended Audience :: Developers",
        "Programming Language :: Python :: 3",
        "Programming Language :: Python :: 3.8",
        "Programming Language :: Python :: 3.9",
        "Programming Language :: Python :: 3.10",
        "Programming Language :: Python :: 3.11",
        "Operating System :: OS Independent",
    ],
)
