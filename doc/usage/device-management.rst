Device Management
=================

.. _device-management:

Connection
-----------

To connect to a ThunderScope, libtslitex provides an Open and Close methods.  :code:`thunderscopeOpen` returns an instance handle that is used in all other libtslitex APIs.  When finished with the ThunderScope or on program-exit, be sure to call :code:`thunderscopeClose` with the handle to release the device and free internal memory resources.  Not calling the close method will cause resources to leak.

If there are multiple ThunderScope devices present on the system, you can query each by an index, then examine the returned info properties to match a device by it's Serial Number or OS-Specific path string.

.. code-block:: C

    #define MY_TS_SERIAL "TS0001"

    int main (void) {
        int idx = 0;
        tsDeviceInfo_t infos;
        tsHandle_t ts_dev;
        int list_result;

        // Look at available ThunderScope devices
        do {
            list_result = thunderscopeListDevices(idx, &infos);

            if (0 == strncmp(infos.serial_number, MY_TS_SERIAL, TS_IDENT_STR_LEN)) {
                break;
            }
            idx++;
        } while (list_result == TS_STATUS_OK);

        if (list_result != TS_STATUS_OK) {
            // Not found
            return -1;
        }

        // Open
        ts_dev = thunderscopeOpen(idx, false);

        //Do Stuff Here

        // Close when finished
        thunderscopeClose(ts_dev);
    }
..


ThunderScope Status
-------------------

The ThunderScope current state can be queried to monitor voltages, temperature and the current state of miscillaneous I/O.


+---------------+--------------------------------------------------------+
| Status Flag   | Description                                            |
+===============+========================================================+
| ADC State     | State of the ADC Run control                           |
+---------------+--------------------------------------------------------+
| ADC Sync      | State of gateware acquisition sync to the ADC data bus |
+---------------+--------------------------------------------------------+
| Power State   | Indicates power control of the Acquisition subsystem   |
+---------------+--------------------------------------------------------+
| PLL State     | Indicates the PLL is out of reset                      |
+---------------+--------------------------------------------------------+
| AFE State     | Indicates power control of the Front-End rails         |
+---------------+--------------------------------------------------------+
| Local Osc Clk | Clock valid status of the local oscillator             |
+---------------+--------------------------------------------------------+
| Ref IN Clk    | Clock valid status of the reference input              |
+---------------+--------------------------------------------------------+
| PLL Lock      | Indication of the Clock generator PLL lock             |
+---------------+--------------------------------------------------------+
| PLL Low       | Indicates that the Input Clock is too low              |
+---------------+--------------------------------------------------------+
| PLL High      | Indicates that the Input Clock is too high             |
+---------------+--------------------------------------------------------+
| PLL Alt       | Clock generator is using the alternate clock source    |
+---------------+--------------------------------------------------------+

The ThunderScope reports several status ADC values for the FPGA temperature and various voltage rails.

+----------------------+------------------------------------------------------------+
| Value                | Description                                                |
+======================+============================================================+
| Temp_C               | Temperature reported by the FPGA, in millidegrees Celcius  |
+----------------------+------------------------------------------------------------+
| VCC Int              | FPGA VCC INT Reference Voltage, in millivolts              |
+----------------------+------------------------------------------------------------+
| VCC AUX              | FPGA VCC AUX Reference Voltage, in millivolts              |
+----------------------+------------------------------------------------------------+
| VCC BRAM             | FPGA VCC BRAM Reference Voltage, in millivolts             |
+----------------------+------------------------------------------------------------+
| Front-End Power Good | Front-End Power Good status                                |
+----------------------+------------------------------------------------------------+
| ACQ Power Good       | Acquisition Power Good status                              |
+----------------------+------------------------------------------------------------+


Reference Clock
---------------

The ThunderScope can be clocked from either an onboard 10MHz oscillator or an external source, typically also at 10MHz.  When using the internal clock source, the Reference Clock port on the ThunderScope may optionally be used to drive a reference clock output.  This port is disabled by default.

Reference Input
~~~~~~~~~~~~~~~~

The REFCLK IN/OUT port can be connected to an appropriate reference input.  Using the :code:`thunderscopeRefClockSet` method to set the clock mode to **IN** and set the nominal input frequency, libtslitex will configure the clock generated (ZL30260) to produce the ADC clock.  Refer to the clock generated datasheet for an acceptable range of input clock frequencies.

Reference Output
~~~~~~~~~~~~~~~~~

The REFCLK IN/OUT port can also output a reference clock that is driven from the same PLL as the ADC sample clock.  Use the :code:`thunderscopeRefClockSet` method to set the clock mode to **OUT** with the desired output frequency.  The frequency should be an integer division of the sample clock to be generated correctly.

External Sync
-------------

The ThunderScope has a SYNC/AUX port that can provide an input for synchronizing captured data with an external trigger source.  The gateware captures a rising edge on this input, and marks the event by storing the current sample count to a FIFO.  libtslitex will return the captured event using the :code:`thunderscopeEventGet` method.  The sample number is an absolute number corresponding to the reported sample number of a sample buffer as fetched with the :code:`thunderscopeReadCount` method.

Firmware Update
----------------

The gateware on the ThunderScope is upgradable.  libtslitex provides the API needed to flash a new bitstream to the on-board SPI flash.  A firmware update may be run by passing an appropriate ``.bit`` bitstream file to the :code:`thunderscopeFwUpdate` method.  This method will block until the firmware update is complete or has failed with an error response.  The ThunderScope must be reset to load the new gateware, this may be disconnecting and reconnecting a hot-plug device like the USB4 variant, or by power cycling the host PC for an installed PCIe device.
