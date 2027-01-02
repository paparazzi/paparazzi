.. user_guide imu_rpm_notch

========================
IMU RPM notch filtering
========================

Motor and propeller vibrations show up in the gyroscope and accelerometer measurements
at the rotation frequency of each motor (RPM / 60 Hz) and at its multiples, the harmonics.
When motors report their RPM, the :doc:`imu_common <../modules/imu_common>` module can put a narrow
notch filter on each of these frequencies, and move it as the RPM changes.

The notches are applied on every raw gyro and accel sample, before the low-pass filter,
the scaling and the integration of the IMU module. Each sensor uses its own sample rate.

.. note::

    The RPM notch filter is **disabled by default**. When it is disabled, no code is compiled in
    and no RAM is used.


Requirements
============

* A motor driver that sends RPM through the ``ACT_FEEDBACK`` ABI message, for example DShot,
  UAVCAN, ESC32, the Bebop and Disco actuators, or the ``rpm_sensor`` module.
* A valid sample rate reported by the IMU driver.

.. tip::

    With DShot, bidirectional telemetry (``DSHOT_BIDIR``) gives an RPM update for every motor on every
    actuator commit. Serial telemetry also works, but the ESCs are polled one after the other, so
    each motor is only updated now and then (see ``RPM_TIMEOUT_US``). Only new telemetry frames are
    reported, so a dead telemetry link switches the notches off.


Quick start
===========

Enable the notches in the ``IMU`` section of your airframe file:

.. code-block:: xml

    <section name="IMU" prefix="IMU_">
      <define name="GYRO_RPM_HARMONICS" value="2"/>
      <define name="ACCEL_RPM_HARMONICS" value="1"/>
      <define name="RPM_NB_MOTORS" value="4"/>
    </section>

This is a reasonable start for a quadrotor with DShot bidirectional telemetry. Leave the other settings
at their default value, then compare the gyro spectra from flight logs with and without the notches
(``LOG_HIGHSPEED`` logs every sample at the IMU sample rate).


How it works
============

For each motor, the RPM feedback is low-pass filtered, and the frequency of harmonic *h* is
*h* × RPM / 60 Hz. Each harmonic has one notch per sensor, shared by the 3 axes.

The notches only act inside a frequency band:

* the lower edge is ``RPM_NOTCH_MIN_HZ``, to stay away from the frequencies used by the flight control,
* the upper edge is 0.48 times the sensor sample rate, just under the Nyquist frequency.

Near both edges, the notch depth fades in over ``RPM_NOTCH_FADE_HZ``, so a harmonic crossing an edge
does not switch on or off abruptly. Outside the band, the notch has no effect.

With the default values, a harmonic at 120 Hz gets a notch at 40% depth, and from 150 Hz up it gets
the full notch.

If a motor stops sending RPM for more than ``RPM_TIMEOUT_US``, its notches are bypassed, and its RPM
estimate starts over on the next value.

The filter is a second-order notch built with a topology-preserving transform (TPT, see
``sw/airborne/filters/notch_filter_tpt.h``). Its centre frequency can be changed while running without
glitches, so the notches follow the RPM smoothly.


Settings
========

All settings are defines of the ``IMU`` section (prefix ``IMU_``).

Enabling
--------

.. list-table::
    :header-rows: 1
    :widths: 25 15 60

    * - Define
      - Default
      - Description
    * - ``GYRO_RPM_HARMONICS``
      - 0
      - Number of harmonics notched per motor on each gyro, from 0 to 3. 1 notches the rotation frequency
        only, 2 adds twice the rotation frequency, 3 adds three times the rotation frequency.
    * - ``ACCEL_RPM_HARMONICS``
      - 0
      - Same for the accelerometers, set separately.
    * - ``RPM_NB_MOTORS``
      - ``ACTUATORS_NB``
      - Number of motors tracked. Each motor gets a slot the first time it sends RPM, so servos without
        RPM feedback don't use one. Set it to the real motor count to save RAM. A motor beyond this count
        is not notched.

The RPM filtering is compiled in when one of the harmonic counts is not zero.
The RAM used is about 48 bytes × motors × harmonics × number of IMUs, for each of gyro and accel.
For example, 4 motors with 3 gyro harmonics on one IMU use about 0.6 KB.

RPM input
---------

.. list-table::
    :header-rows: 1
    :widths: 25 15 60

    * - Define
      - Default
      - Description
    * - ``RPM_FEEDBACK_ID``
      - ``ABI_BROADCAST``
      - Sender ID of the ``ACT_FEEDBACK`` messages used. The default accepts all drivers; set the ID of one
        driver if several of them report RPM.
    * - ``RPM_LPF_HZ``
      - 150
      - Cut-off frequency (Hz) of the first-order low-pass filter on each motor RPM. It uses the actual time
        between two updates, so it works at any feedback rate. 0 uses the raw RPM.
    * - ``RPM_TIMEOUT_US``
      - 100000
      - Time (µs) without new RPM after which the notches of a motor are bypassed. Increase it if the
        notches keep dropping out with slow RPM feedback, such as DShot serial telemetry.

Notch shape and frequency band
------------------------------

.. list-table::
    :header-rows: 1
    :widths: 25 15 60

    * - Define
      - Default
      - Description
    * - ``RPM_NOTCH_Q``
      - 5
      - Quality factor of the notches. The notch is about frequency / Q wide (40 Hz at 200 Hz with Q = 5).
        A higher Q gives a narrower notch with less delay, but needs a more accurate RPM.
    * - ``RPM_NOTCH_MIN_HZ``
      - 100
      - Lower edge (Hz) of the frequency band. The upper edge is 0.48 times each sensor sample rate.
    * - ``RPM_NOTCH_FADE_HZ``
      - 50
      - Width (Hz) over which the notch depth fades in at both band edges. 0 switches the notches on and
        off at the edges.

Computation cost
----------------

.. list-table::
    :header-rows: 1
    :widths: 25 15 60

    * - Define
      - Default
      - Description
    * - ``RPM_NOTCH_RETUNE_HZ``
      - 0.5
      - A notch is only recomputed when its harmonic frequency moved more than this (Hz). The filtered RPM
        changes slightly all the time, and recomputing the coefficients is expensive.
    * - ``RPM_NOTCH_RATE_TOL``
      - 0.01
      - All notches are recomputed when the measured sensor sample rate drifts by more than this fraction.
        Smaller jitter is ignored. Recomputing does not reset the filter states.


Tuning
======

* Start with 2 or 3 gyro harmonics and 1 accel harmonic, and check the spectra of high-speed logs.
* If the motor peaks are only partly removed, the RPM may be inaccurate or the motor poles misconfigured
  (``DSHOT_MOTOR_POLES``): check that the peaks match *h* × RPM / 60, then lower ``RPM_NOTCH_Q`` if needed.
* If noise remains below 100 Hz with slow motors, lower ``RPM_NOTCH_MIN_HZ``, keeping it well above
  the bandwidth of the flight control.
* Each notch adds a little phase delay below its centre frequency. Use as few harmonics as the spectra
  require.
