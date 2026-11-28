Architecture
============

.. _architecture:

libtslitex is organized as a set of modules that expose the Thunderscope hardware.  Each
module is compiled into the shared/static library.


Module Overview
~~~~~~~~~~~~~~~

+-------------------+------------------------------------------------------------------------------+
| Module            | Description                                                                  |
+===================+==============================================================================+
|| ``adc``          || Hardware controller for the HMCAD15xx ADC.                                  |
||                  || Drives sample rate, resolution, per-channel                                 |
+-------------------+------------------------------------------------------------------------------+
| ``afe``           | Hardware controller for the Analog Front End (AFE).                          |
+-------------------+------------------------------------------------------------------------------+
| ``spi``           | Driver for the SPI bus used by the AFE amplifiers and ADC.                   |
+-------------------+------------------------------------------------------------------------------+
| ``i2c``           | Driver for the I2C bus used by the trim DAC and trim digital potentiometer.  |
+-------------------+------------------------------------------------------------------------------+
| ``gpio``          | Driver for the GPIO pins used to control termination, attenuation, coupling. |
+-------------------+------------------------------------------------------------------------------+
| ``platform``      | Platform-specific configuration for the Thunderscope.                        |
+-------------------+------------------------------------------------------------------------------+
| ``samples``       | Sample engine that manages DMA buffers for reading samples.                  |
+-------------------+------------------------------------------------------------------------------+
| ``events``        | Event subsystem for capturing and generating events.                         |
+-------------------+------------------------------------------------------------------------------+
| ``spiflash``      | Driver for the SPI flash storing bitstreams, calibration, user data.         |
+-------------------+------------------------------------------------------------------------------+
| ``ts_channel``    | Channel management layer that coordinates AFE/ADC for each channel.          |
+-------------------+------------------------------------------------------------------------------+
| ``ts_data``       | Data layer that reads and parses factory calibration data.                   |
+-------------------+------------------------------------------------------------------------------+
| ``ts_fw_manager`` | Firmware manager for fetch/storing content in flash.                         |
+-------------------+------------------------------------------------------------------------------+
| ``util``          | Miscellaneous helper functions, logging macros, timing utilities.            |
+-------------------+------------------------------------------------------------------------------+


Header / Source Relationship
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

- ``include/thunderscope.h`` exposes the public API.
- ``include/ts_common.h`` defines the shared types and status codes.
- ``include/ts_calibration.h`` exposes calibration and factory provisioning API.
- Each ``src/*.c`` module implements its corresponding header.

Module Diagram
~~~~~~~~~~~~~~~

.. note:: TODO
