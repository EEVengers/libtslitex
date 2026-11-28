Flash Layout
============

.. _flash-layout:

The Thunderscope has the bitstream stored to QSPI flash.  Around the pair of bitstreams, flash space is available to store extra data.  The size and location of each partition of the flash is detailed in the following table:

**Beta A50T/Dev/Prod (0x80_0000):**

+----------------------+--------------------------+
| Address Range        | Content                  |
+----------------------+--------------------------+
|| 0x000000 - 0x27FFFF || Factory Bitstream       |
|| 0x280000 - 0x3EFFFF || Factory Data            |
|| 0x3F0000 - 0x3FFFFF || Barrier A               |
|| 0x400000 - 0x67FFFF || Primary Bitstream       |
|| 0x680000 - 0x68FFFF || Barrier B               |
|| 0x690000 - 0x7FFFFF || Available for User Data |
+----------------------+--------------------------+

Factory Bitstream
-----------------

The bitstream is stored twice, the first copy is treated as a golden/fallback image that can be used to recover from a corrupted Primary image. 

Factory Data
------------
.. _flash-layout-factory-data:

This partition stores manufacturing data and calibration data.  This data is generally treated as read-only unless you are performing the factory provisioning process.

Primary Bitstream
-----------------

The Primary bitstream is loaded by default when power is applied to the device. This bitstream is user-upgradable with a firmware update.

User Data
---------

The User Data partition is available to use as an application sees fit. A generic read/write API is provided that uses an offset address from the start of the partition.

Barrier A/B
-----------

Barrier partitions hold control words for the Artix7 FPGA to signify that the end of a bitstream.  The ROM loader will reach these partitions when the bitstream partition has been corrupted and redirect to the fallback image.  See `XAPP1247 <https://docs.amd.com/v/u/en-US/xapp1247-multiboot-spi>`_ for more detail.

Appendix
--------

Beta A100T/A200T Flash Layout
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Beta units built with A100T and A200T modules have larger flash chips and a different flash layout.  The same sections are present, just with different size and locations.

**A100T/A200T (0x200_0000):**

+-------------------------+----------------------------+
| Address Range           | Content                    |
+-------------------------+----------------------------+
|| 0x0000000 - 0x0AFFFFF  || Factory Bitstream         |
|| 0x0B00000 - 0x0FEFFFF  || Factory Data              |
|| 0x0FF0000 - 0x0FFFFFF  || Barrier A                 |
|| 0x1000000 - 0x1AFFFFF  || Primary Bitstream         |
|| 0x1B00000 - 0x1B0FFFF  || Barrier B                 |
|| 0x1B10000 - 0x1FFFFFF  || Available for User Data   |
+-------------------------+----------------------------+
