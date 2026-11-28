Channel Control
===============

.. _channel-control:

ThunderScope has 4 channel inputs that can be controlled independently.  ThunderScope only has a single ADC, so configuration of Sample mode and Sample rate affect all active channels.

Front-End Control
-----------------

The :code:`thunderscopeChannelConfig{G|S}et` API allows an application to fetch and update the configuration of a channel front-end.  A typical update of a parameter would use a Get-Modify-Set paradigm.  Parameters are set using the :code:`tsChannelParam_t` struct and a channel index (0-3).

+----------------+--------------------------------------+
| Parameter      | Description                          |
+================+======================================+
| Volt_Scale_uV  | Chanel Full-Scale Value (microvolts) |
+----------------+--------------------------------------+
| Volt_Offset_uV | Chanel Offset Value (microvolts)     |
+----------------+--------------------------------------+
| Bandwidth      | Channel Bandwidth Filter             |
+----------------+--------------------------------------+
| Coupling       | AC/DC Coupling                       |
+----------------+--------------------------------------+
| Termination    | 1M or 50-Ohm Termination             |
+----------------+--------------------------------------+ 
| Active         | Channel Active flag                  |
+----------------+--------------------------------------+

Active
~~~~~~

The selected Channel can be enabled or disabled with the `Active` flag.  Active channels will be routed to the ADC and be present in the sample buffers transferred from the ThunderScope device.

Scale
~~~~~

The ThunderScope channels support a wide range of voltages.  The scale parameter of the channel controls the amount of gain applied to the signal in addition to an ~50x attenuator that extends the usable input range.  The value is provided as the peak-peak voltage range of a channel in microvolts.

Because the Scale parameter can accept a request for a microvolt precision range, the actual scale applied is rounded up the next available range as determined by the LMH6518 capabilities and the current calibration on that channel.  Because of this it is important to read back the actual Scale after setting a channnel active to use in interpreting the sample data for that channel.

If required, the Channel's attenuator will be automatically enabled.

Offset
~~~~~~

An Offset can be applied to each channel that shifts the input voltage range up or down.  This offset is sensitive to the current temperature of the device and may be adjusted as the device warms up with use.

Bandwidth
~~~~~~~~~

Each Channel can apply a bandwidth filter in the programmable-gain amplifier (LM6H518).  The table below lists the available bandwidth filters:

+------------------+
| Bandwidth Filter |
+==================+
| 20 MHz           |
+------------------+
| 100 MHz          |
+------------------+
| 200 MHz          |
+------------------+
| 350 MHz          |
+------------------+
| 650 MHz          |
+------------------+
| 750 MHz          |
+------------------+
| Full (900 MHz)   |
+------------------+

The bandwidth is defaulted to the full 900 MHz range to support the 500 MHz channel bandwidth of the full signal chain.

Coupling
~~~~~~~~

Each channel can select between DC and AC coupled.

This setting defaults to DC coupled.

Termination
~~~~~~~~~~~

Each channel can select between 1M or 50-Ohm termination settings.  Each channel defaults to 1M termination.

+-------------+-------------------------------------------------------------------------------------------+
| Termination | Description                                                                               |
+=============+===========================================================================================+
| 1M          | High-Impedance termination, generally used with a probe.                                  |
+-------------+-------------------------------------------------------------------------------------------+
| 50-Ohm      | Switches in a 50-Ohm termination resistor to ground for impedance matching of the source. |
+-------------+-------------------------------------------------------------------------------------------+

ADC Sampling Modes
------------------

The ADC used in ThunderScope supports 8-bit and 12-bit modes of operation.  12-Bit mode will expand sample data from 12 to 16-bit words.  When padding is added, control is given to either justify the 12-bit samples to the MSB or LSB.

+------------+---------+--------------+---------------+
|Sample Mode | Bits    | Contents     | Maximum Value |
+============+=========+==============+===============+
|8-Bit       | `7:0`   | Sample Data  | `255`         |
+------------+---------+--------------+---------------+
|12-Bit MSB  | `15:4`  | Sample Data  | `65535`       |
|            |         |              |               |
|            | `3:0`   | Zeros        |               |  
+------------+---------+--------------+---------------+
|12-Bit LSB  | `15:12` | Zeros        | `4095`        |
|            |         |              |               |
|            | `11:0`  | Sample Data  |               |
+------------+---------+--------------+---------------+

The data returned in the sample buffers should be multiplied by the :code:`Volt_Scale_uV` value returned by :code:`thunderscopeChannelConfigGet` as this gives the actual calibrated value for the full-scale value.


Sample Rate
-----------

The sample rate is configured in the hardware clock generator.  The clock generator is driven from an on-board 10MHz crystal, or optionally from an external clock source.

The maximum clock rate is determined by the sample mode configured in the ADC.  The maximum sample rate for each mode is then shared among all the active channels.

+-------------+---------------------+
| Sample Mode | Maximum Sample Rate |
+=============+=====================+
| 8-Bit       | 1 GSps              |
+-------------+---------------------+
| 12-Bit      | 660 MSps            |
+-------------+---------------------+

Set the sample rate for the number of channels active.  If the rate is higher than supported by the current channel configuration, it will automatically be capped to the highest possible rate.  Likewise, setting more channels active will automatically derate the sample rate.  However you must explicitly adjust the sample rate higher after disabling channels if you want to resume sampling at the higher rate.

+----------------------+---------------+---------------+
| Num Channnels Active |  8-Bit Mode   |  12-Bit Mode  |
+======================+===============+===============+
| 1                    | 1 GSps        |  660 MSps     |
+----------------------+---------------+---------------+
| 2                    | 500 MSps      |  330 MSps     |
+----------------------+---------------+---------------+
| 4                    | 250 MSps      |  165 MSps     |
+----------------------+---------------+---------------+
