# catkin_python_setup() entry point. Falls back to plain setuptools so that
# `pip install -e .` also works on a machine without ROS.
try:
    from catkin_pkg.python_setup import generate_distutils_setup
    from distutils.core import setup
    d = generate_distutils_setup(packages=["scot_bench"], package_dir={"": "src"})
    setup(**d)
except ImportError:
    from setuptools import setup
    setup(
        name="scot_bench",
        version="0.1.0",
        packages=["scot_bench"],
        package_dir={"": "src"},
        python_requires=">=3.8",
        install_requires=["numpy", "scipy", "pyyaml"],
        extras_require={"plots": ["matplotlib"], "mot": ["motmetrics"]},
    )
