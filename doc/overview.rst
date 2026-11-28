Overview
========

.. _overview:

Libtslitex is a hardware control library for the Thunderscope.  The library enables an application to do the following:

1. Connect to a device
2. Configure each of the four channels
3. Read captured samples
4. Perform firmware updates

More description of the features of the library are in the :ref:`Usage <usage>` section.  An explanation of the library's structure is expanded upon in the :ref:`Architecture <arch-index>` docs.

.. image:: thunderscope.png
   :alt: Thunderscope
   :height: 400


Build
-----

Prerequisites
~~~~~~~~~~~~~

.. tab:: Linux

   Install the following prerequisites:

   - GDB or Clang compiler
   - CMake
   - Git

.. tab:: Windows

   Install the following prerequisites:

   - VS 2022 or later Build Tools
   - CMake
   - Git

.. tab:: MacOS

   Install the following prerequisites:
   
   - XCode tools
   - CMake
   - Git

Build Library and Examples
~~~~~~~~~~~~~~~~~~~~~~~~~~

.. tab:: Linux

   .. code-block:: shell

      mkdir build
      cmake -B build -S . -DCMAKE_BUILD_TYPE=<Debug|Release>
      cmake --build build

.. tab:: Windows

   .. code-block:: shell

      mkdir build
      cmake -B build -S .
      cmake --build build --config <Debug|Release>

.. tab:: MacOS

   .. code-block:: shell

      mkdir build
      cmake -B build -S . -DCMAKE_BUILD_TYPE=<Debug|Release>
      cmake --build build


Output binaries are placed in the ``build/artifacts`` folder.  Default build target includes the library and examples.


Python Bindings
---------------

To build the Python bindings, first install ``pipx`` and ``cython``.  The easiest way is in a
virtual environment:

.. code-block:: shell

   python -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt

Now build the ``PyBindings`` target with CMake.  If an error about a module not being installed
appears, recreate the CMake cache:

.. code-block:: shell

   mkdir build
   cmake --fresh -B build -S . -DCMAKE_BUILD_TYPE=Release
   cmake --build build -t PyBindings

The wheel is built to the ``build/bindings/python/dist`` folder and can be installed with ``pip``. Note, the pybindings should be built in release mode unless you explicitly have debug symbols for python to link to.

Building Documentation
----------------------

To build the documentation, you must have doxygen installed and in your path.  Similar to the Python bindings, the documentation is built with the Sphinx library and can be installed in a virtual environment.

.. code-block:: shell

   python -m venv .venv
   source .venv/bin/activate
   pip install -r requirements.txt

Build the documentation using CMake:

.. code-block:: shell

   mkdir build
   cmake --fresh -B build -S .
   cmake --build build -t docs

The documentation HTML files are created in the ``build/artifacts/docs`` folder.
