# Thunderscope Library

This repository provides a library for the LiteX Thunderscope gateware.  It is built upon the litepcie driver and includes the register definition files from the Thunderscope gateware build.  The Thunderscope litepcie driver should be built separately.

![image](doc/thunderscope.png)

## Requirements

For the Windows build, requires:
- VS 2022
- Cmake

## Build

```cmd
> cd build
> cmake ..
> cmake --build .
```
Output binaries are in the `build/artifacts` folder.

## Bindings

### Python

To build the python bindings, you must first have pipx and cython installed. The easiest way to set this up is in a virtual env.

```bash
> python -m venv .venv
> source .venv/bin/activate
> pip install -r requirements.txt
```

Now you can build the `PyBindings` target with cmake.  If you get an error about some module not being installed, recreate the cmake cache with `cmake --fresh ..`

```bash
> mkdir build
> cmake --fresh -B build -S . -DCMAKE_BUILD_TYPE=Release
> cmake --build build -t PyBindings
```

The wheel is built to the `build/bindings/python/dist` folder and can be installed with pip.

## Building Documentation

To build the documentation, you must have doxygen installed and in your path.  Similar to the Python bindings, the documentation is built with the Sphinx library and can be installed in a virtual environment.


```bash
> python -m venv .venv
> source .venv/bin/activate
> pip install -r requirements.txt
```
Build the documentation using CMake:

```bash
> mkdir build
> cmake --fresh -B build -S .
> cmake --build build -t docs
```

The documentation HTML files are created in the ``build/artifacts/docs`` folder.