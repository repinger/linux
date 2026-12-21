.. SPDX-License-Identifier: GPL-2.0-only

Kernel driver it5571-fan
========================

Supported chips:

  * ITE IT5571 Embedded Controller (chip ID 0x5571)
  * Prefix: 'it5571_fan'
  * Addresses: Super I/O I2EC indirect window (ports 0x4e/0x4f or 0x2e/0x2f)

Description
-----------

This driver provides fan RPM monitoring and independent PWM control on laptops
whose ITE IT5571 Embedded Controller (EC) does not expose standard ACPI or WMI
fan interfaces.

Registers are accessed through the IT5571 Super I/O I2EC indirect window
(index/data registers 0x2e/0x2f -> I2EC address high 0x11, low 0x10, data 0x12).
Port access is serialized with ``request_muxed_region()``.

Because the IT5571 runs vendor-specific 8051 firmware, channel wiring, duty
cycle ceilings (``CTR``), tachometer clock divisors, and whether the EC
periodically overwrites duty registers vary by board. Supported systems are
therefore matched via DMI and described by ``struct it5571_fan_config``.

Supported systems
-----------------

+------------------------------+-----------+-------------+----------+----------+---------+------------+
| Model                        | Vendor    | Board       | SIO port | DCR regs | Tach    | Refresh    |
+==============================+===========+=============+==========+==========+=========+============+
| IdeaPad Pro 5 14IRH8 (83AL)  | LENOVO    | LNVNB161216 | 0x4e     | 0x1804,  | 0x181e, | 10 ms      |
|                              |           |             |          | 0x1805   | 0x1820  | (DCR 0-127)|
+------------------------------+-----------+-------------+----------+----------+---------+------------+

Hardware notes for IdeaPad Pro 5 14IRH8 (83AL, BIOS LJCN40WW, EC 1.28)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

* ``GZFD._WDG`` advertises WMI Other Mode GUID ``DC2A8805`` (``AE``), but no
  ``WMAE`` method exists in firmware; ``lenovo-wmi-other`` cannot control fans.
* ``GZFD.WMAA`` only implements dGPU/iGPU methods, so ``lenovo-wmi-gamezone``
  fails ``platform_profile`` probe. Platform profiles and ``fan_mode`` are
  handled by ``ideapad_laptop`` (``VPC2004:00``).
* Hardware duty registers ``DCR2`` (0x1804) and ``DCR3`` (0x1805) use range
  0..127 (0x00..0x7f); values above 0x7f wrap modulo 128. The driver scales
  standard hwmon ``0..255`` values to ``0..dcr_max``.
* Tachometer formula ``2156250 / raw`` matches the EC firmware's own RPM
  values at 0x0800..0x0801 (fan 1) and 0x0802..0x0803 (fan 2).
* The EC overwrites ``DCR2``/``DCR3`` roughly every 50 ms, so manual mode
  refreshes active channels every 10 ms via delayed work.

Sysfs interface
---------------

Up to four channels are defined; only channels ``1..fan_count`` are visible.

==============  ================================================================
Attribute       Description
==============  ================================================================
``fanX_input``  Fan speed in RPM (RO). Returns 0 when stopped (raw 0 or 0xffff).
``pwmX``        Fan duty cycle, 0..255 (RW). In manual mode returns the
                requested value; in auto mode reads and scales the hardware DCR.
``pwmX_enable`` Control mode (RW):

                * ``1``: manual control
                * ``2``: automatic EC control (default)
==============  ================================================================

When switching from ``2`` (auto) to ``1`` (manual) before ``pwmX`` has been
written, ``pwmX`` is seeded from the current hardware DCR value.

On module unload or system suspend, the refresh work is canceled so the EC
immediately resumes automatic thermal control.

Module parameters
-----------------

``force`` (bool, default ``0``)
  Bypass DMI matching and load using the default 0x4e register map. Chip ID
  ``0x5571`` is still verified. Use only for testing boards whose register map
  is known to match; writing wrong ``DCR`` channels or exceeding ``CTR`` can
  misdrive hardware or wrap duty cycle.

Usage
-----

::

  H=$(grep -l '^it5571_fan$' /sys/class/hwmon/hwmon*/name | xargs dirname)

  # Manual mode (0 = off, 255 = full)
  echo 1 | sudo tee "$H/pwm1_enable" "$H/pwm2_enable"
  echo 128 | sudo tee "$H/pwm1" "$H/pwm2"

  # Read RPM
  cat "$H/fan1_input" "$H/fan2_input"
  sensors it5571_fan-*

  # Return to automatic EC control
  echo 2 | sudo tee "$H/pwm1_enable" "$H/pwm2_enable"

Adding support for a new board
------------------------------

Define a ``struct it5571_fan_config`` entry and add a matching entry in
``it5571_fan_dmi_table`` in ``drivers/hwmon/it5571-fan.c``:

* ``sio_port``: Super I/O index port (``0x4e`` or ``0x2e``).
* ``fan_count``: Number of fans (1..4).
* ``dcr_reg[]``: Internal EC ``DCR`` address per fan.
* ``tach_reg[]``: Internal EC tachometer LSB address per fan (MSB at ``+1``).
* ``dcr_max``: Maximum valid ``DCR`` value (matches the channel's ``CTR``).
* ``tach_num``: Tachometer RPM numerator (``RPM = tach_num / raw``).
* ``refresh_ms``: Periodic refresh interval in ms, or ``0`` if the EC does not
  overwrite ``DCR`` registers in automatic mode.

Limitations and risks
---------------------

* Manual mode overrides EC thermal protection; setting a low ``pwmX`` under
  load can overheat the system.
* I2EC access is muxed only against other host drivers, not against the EC
  firmware itself.
