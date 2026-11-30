from setuptools import setup

setup(
    name="handeye_calibration",
    version="0.1.0",
    packages=["handeye_calibration"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/handeye_calibration"]),
        ("share/handeye_calibration", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="IDC VLA",
    maintainer_email="dev@example.com",
    description="Read-only interactive hand-eye calibration capture",
    license="Apache-2.0",
    entry_points={"console_scripts": ["handeye_collect = handeye_calibration.collector:main"]},
)
