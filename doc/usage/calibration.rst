Calibration
===========

.. _calibration:

Libtslitex expects a Factory Calibration to be stored in the :ref:`Factory Partition <flash-layout-factory-data>`.  The factory calibration will be loaded when a ThunderScope instance is opened.

There is also an API to provide new calibration data from the application.  Calibration is split into two parts, the ADC calibration contains scaling parameters for each input that accounts for loading and sample rate effects, and per-channel calibration of the front-end components for scale and offset accuracy.

Calibration data can be determined by manually adjusting the parameters of the front-end components such as the programmable-gain amplifier and the ADC branch-gains.  By controlling each parameter of the signal chain, the actual scale correction factors can be updated in the library such that the calculated offset and scale configuration for a channel result in more accurate actual values for these settings.

The actual procedure for determing the calibration values is left to the application to define.
