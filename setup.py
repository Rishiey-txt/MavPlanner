from setuptools import setup

setup(
    name="mavplanner",
    version="0.1.0",
    packages=["mavplanner"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/mavplanner"]),
        ("share/mavplanner", ["package.xml"]),
        ("share/mavplanner/launch", ["launch/mavplanner.launch.py", "launch/mavros_terrain.launch.py"]),
    ],
    zip_safe=False,
    test_suite="test.test_mission_unittest",
    entry_points={"console_scripts": ["mavplanner = mavplanner.app:main"]},
)
