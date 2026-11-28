Acquisition
===========

.. _acquisition:

The acquisition subsystem captures samples from the Thunderscope ADC and delivers them
to the host.  It is made up of two components: the sample engine that manages DMA buffers,
and a synchronized event controller that delivers events from an external trigger or
drives a trigger out from a SW trigger or at a periodic rate.


Sample Stream
~~~~~~~~~~~~~

The sample engine manages the DMA buffers used to transport samples from the host.  The
sample buffer should be read in increments of the size defined by ``TS_SAMPLE_BUFFER_SIZE``
so the kernel drivers can manage buffers appropriately.


Sample Modes
^^^^^^^^^^^^

- 8-bit: up to 1 GHz samples per second.
- 12-bit: up to 660 MHz samples per second.
- 14-bit: up to 125 MHz samples per second.

The minimum sample rate across all modes is 15 MHz.

Sample Processing
~~~~~~~~~~~~~~~~~

.. note:: TODO


Event Controller
~~~~~~~~~~~~~~~~

.. note:: TODO
