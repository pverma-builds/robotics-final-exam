from glob import glob
from setuptools import setup

setup(
    name="omni_exam",
    version="0.1.0",
    packages=["omni_exam"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/omni_exam"]),
        ("share/omni_exam", ["package.xml"]),
        ("share/omni_exam/launch", glob("launch/*.py")),
        ("share/omni_exam/worlds", glob("worlds/*.sdf") + glob("worlds/*.png")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["omni_traj = omni_exam.omni_traj_node:main"]},
)
