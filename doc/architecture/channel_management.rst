Channel Management
==================

.. _channel-management:

The Channel Management subsystem controls the Analog Front End (AFE) of each Thunderscope
channel.  It manages gain/offset, bandwidth filtering, termination, attenuation, and
coupling, and it provides the channel management functions that coordinate the ADC across
the four channels.


Channel Controller
~~~~~~~~~~~~~~~~~~

The channel controller layer coordinates the AFE and ADC for each channel.

Channel Controller Design
-------------------------

.. note:: TODO


AFE
~~~

Each channel's AFE combines the variable-gain amplifier, trim DAC, trim digital potentiometer,
and GPIO controls for termination, attenuation, and coupling.

AFE Module Design
-----------------

.. note:: TODO


ADC
~~~

The ADC module controls the sampling configuration for the HMCAD1520 and sets the sample clock configuration.

ADC Module Design
-----------------

.. note:: TODO
