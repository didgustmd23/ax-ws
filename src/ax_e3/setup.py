from setuptools import find_packages, setup


package_name = "ax_e3"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "jsonschema"],
    zip_safe=True,
    maintainer="AX Team",
    maintainer_email="team@example.com",
    description="E3 contract-safe inference adapter.",
    license="Apache-2.0",
)
