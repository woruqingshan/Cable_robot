from setuptools import setup
setup(name="environment_camera_bringup", version="0.1.0", packages=[],
      data_files=[("share/ament_index/resource_index/packages", ["resource/environment_camera_bringup"]),
                  ("share/environment_camera_bringup", ["package.xml"]),
                  ("share/environment_camera_bringup/launch", ["launch/environment.launch.py"])])
