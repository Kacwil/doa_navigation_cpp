from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

setup(
    name="ekf_cpp",
    version="0.1",
    ext_modules=[Pybind11Extension(
        "ekf_cpp", ["bindings.cpp"],
        include_dirs=["C:/msys64/ucrt64/include/eigen3"],
        cxx_std=17,
    )],
)