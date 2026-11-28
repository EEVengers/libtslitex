Factory Data Storage
====================

.. _factory-data:

The Thunderscope stores manufacturing data in the factory data partition.


Factory TLV's
~~~~~~~~~~~~~

Data in the Factory Data partition is stored serially as TLV values.
Each TLV has the Tag, Length, Data, and CRC32 checksum.
The checksum value uses the zlib library implementation of CRC32.

``[tag][length][data][crc32]``

- ``tag``: 4 bytes (e.g. ``HWID`` or ``FCAL``)
- ``length``: ``uint32`` Length of data value in bytes, network order
- ``data``: byte array
- ``crc32``: ``uint32``, network order


HWID
~~~~

- Tag: ``HWID``
- Data format: JSON (:doc:`hwid-schema`)

This item contains information about the device, including its Serial Number, Build
configuration, Date of Manufacture, etc.


FCAL
~~~~

- Tag: ``FCAL``
- Data format: JSON (:doc:`fcal-schema`)

This item contains the Factory Calibration parameters for the device.
