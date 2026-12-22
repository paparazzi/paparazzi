.. tutorials beginner sensor_calibration

======================
Sensor Calibration
======================

The Accelerometers and magnetometers must be calibrated for the drone to fly correctly.

Accelerometer calibration
==========================

1. Flash the board with your normal AP firmware (if it is not already on it.)
2. Switch to the "raw sensors" telemetry mode in the GCS via Settings->Telemetry and make sure that *Server* is running without the ``-n`` option.

.. figure:: raw_sensors.jpg
    :alt: How to set raw sensors telemetry
    :align: center

    Set raw sensors telemetry mode

3. Move your IMU/airframe into different positions to record relevant measurements for each IMU axis.

  + It is important that you get the min/max sensor values on each axis: turn and hold the IMU on all six sides of the 'cube' for about 10 seconds per IMU axis.
  + During theses 10 seconds, the IMU must be absolutely static. Don't hold it in your hands as you will introduce too much vibrations, prefer holding it on a wall.

.. note::

    We talk about the **IMU axis** here, not the drone's axis. So be carrefull if IMU axis are not aligned with the drone's axis.
    
.. figure:: acc_calibration.jpg
    :alt: Orientations during accelerometer calibration
    :align: center

    Orientations during accelerometer calibration


4. Stop the server so it will write the log file (to var/logs).
5. Run the Python script on it to get your calibration coefficients and add them to your airframe file:
    
    + run the script:

        ``sw/tools/calibration/calibrate.py -s ACCEL -p var/logs/YY_MM_DD__hh_mm_ss.data``
        
    .. note::

        The calibration script needs scipy and matplotlib python libraries. If you don't have these, install them with ``sudo apt install python3-scipy python3-matplotlib``.


    + If the log file contains logs from more than one aircraft, you will need to use the ``-i <ac_id>`` option, e.g : 

        ``sw/tools/calibration/calibrate.py -i 50 -s ACCEL -p var/logs/YY_MM_DD__hh_mm_ss.data``
    + If you kept the ``-p`` option, the script will show the plots.
    + Add (or replace) the output values from this script to the airframe file in the `IMU` section. For example:
        
        .. code-block:: xml

          <section name="IMU" prefix="IMU_">
            <define name="ACCEL_X_NEUTRAL" value="-40"/>
            <define name="ACCEL_Y_NEUTRAL" value="32"/>
            <define name="ACCEL_Z_NEUTRAL" value="-33"/>
            <define name="ACCEL_X_SENS" value="2.45746358482" integer="16"/>
            <define name="ACCEL_Y_SENS" value="2.46030721866" integer="16"/>
            <define name="ACCEL_Z_SENS" value="2.46583755829" integer="16"/>
            ...
          </section>

.. note::
    For the accelerometer calibration, your autopilot board does not necessarily need to be in your drone's airframe as it depends only on the specific accelerometer chip you have.
    
Magnetometer calibration
=========================

The procedure is very much similar to accelerometer calibration with two differences:

+ On step 3, Slowly spin your aircraft around all axes. Ideally you would spin it around all axes until you have densely covered the whole sphere with magnetometer measurements. (See figure below)
+ On step 5, use the ``MAG`` argument:
 
    ``sw/tools/calibration/calibrate.py -s MAG -p var/logs/YY_MM_DD__hh_mm_ss.data``

.. figure:: mag_calibration.png
    :alt: A good calibration dataset
    :align: center

    A good calibration set
    
The output is an ``IMU_MAG_CALIB`` define: put it in a section without prefix of your airframe file (or
rename it ``MAG_CALIB`` in the *IMU* section, which has the ``IMU_`` prefix), in place of the one you had.

The calibrated magnetometer is 1 where it was calibrated. The tool also writes the field strength there
(``strength``, from the world magnetic model at the GNSS position in the log), so the EKF2 knows the real
field strength when you fly somewhere else. Without GNSS fix in the log (e.g. indoors), give the position
with ``--lat`` and ``--lon``.

.. note::
    For the magnetometer calibration, your autopilot board **needs** to be in your drone's airframe as it depends on all interferences of the environment, like the wires around the magnetometer, the position of the battery, and maybe the position of saturn in the sky.

Gyro-aided magnetometer calibration
-----------------------------------

Instead of covering the whole sphere, the magnetometer can be calibrated from a normal flight. The earth
field is constant, so in the body frame it only turns as the gyros measure: rotations about two axes are
enough, e.g. the turns and the roll and pitch of a flight, or turning the vehicle by hand about its yaw
axis and then about a tilted axis. This also estimates the battery current compensation
(``current_scale``) and the rotation of the magnetometer (``body_to_sensor_f``), which the sphere fit
can't. Two ways:

+ Offline, from the log of a flight:

    ``sw/tools/calibration/calibrate_mag_gyro.py --check var/logs/YY_MM_DD__hh_mm_ss.data``

  The log needs the gyro (``IMU_GYRO_SCALED``), the magnetometer (``IMU_MAG_RAW``, else ``IMU_MAG_SCALED``,
  from which the raw values are rebuilt with the calibration of the flight), the battery current
  (``ENERGY`` or ``IMU_MAG_CURRENT_CALIBRATION``), and for the ground filter, the field strength and
  ``--check``: ``ROTORCRAFT_FP`` (or ``ATTITUDE``) and ``GPS_INT``, at a few Hz or more for the sensors.
  The default telemetry modes don't have all of these together (*raw_sensors* has no
  ``IMU_GYRO_SCALED``, *scaled_sensors* no ``ENERGY`` or ``ROTORCRAFT_FP``): use the log of the SD card
  (``logger_sd_chibios`` with ``flight_recorder``) or a telemetry mode with them.

  The airframe of the flight is needed (its ``BODY_TO_IMU`` rotation, the axis signs and the calibration
  the magnetometer had): keep the ``.log`` of the flight next to the ``.data`` (it has the configuration
  of the flight, of the aircraft of the log), or give the airframe with ``-a``. If that calibration can't
  be read (e.g. ``IMU_MAG_CALIB`` given as a C initializer in ``value``, or a rotation matrix), the tool
  says so, and stops for a log with only ``IMU_MAG_SCALED``. The legacy ``MAG_X_NEUTRAL``/``MAG_X_SENS``
  defines are read, and must be removed when you put the new calibration in: they replace
  ``IMU_MAG_CALIB``.

  Samples near the ground are left out (``--min-height``, 5 m by default), as the field is often disturbed
  at the takeoff spot. The result is checked: the vehicle must have turned about two axes (turns alone at a
  constant bank angle, a hover, or turning by hand about one axis are not enough), every parameter must be
  determined by the motion and the values must be plausible (scales of the axes, neutral, change from
  the calibration of the flight). If a check fails, the tool says why and writes no calibration
  (``--force`` writes it anyway). With ``--no-current``, or a current that doesn't vary, the current
  compensation of the flight is kept.

  ``--check`` compares the magnetic heading with the heading of the estimator, which is a test of the
  calibration when that heading doesn't come from the magnetometer (e.g. a dual GNSS heading). It uses
  ``ATTITUDE`` if in the log, else the eulers of ``ROTORCRAFT_FP``, which are ZXY with
  ``guidance_indi_hybrid`` (detected from the airframe, ``--att-order`` to set it).

+ Online, with the ``mag_calib_gyro`` module: it estimates the same calibration in flight, on top of the
  calibration the airframe has. Its estimate is in the ``MAG_CALIB_GYRO`` message; the *apply to IMU*
  setting sets it in the IMU module once it has converged (keeping the overall scale and the field
  strength of the calibration the IMU has), and
  ``sw/tools/calibration/calibrate_mag_gyro.py --onboard <log>.data`` gives the airframe XML from the
  last estimate in a log. With more than one magnetometer, set ``MAG_CALIB_GYRO_MAG_ID`` to the one
  the estimator uses.

The output is an ``IMU_MAG_CALIB`` define, as for the sphere fit, merged with the other magnetometers of the
airframe: put it in a section without prefix of your airframe file (or rename it ``MAG_CALIB`` in the *IMU*
section), in place of the one you had.


IMU orientation
================

The drone must know how your IMU is oriented.

The drone axis are defined like so:

- Z is vertical down, aligned with the gravity
- X is toward the front of the drone
- Y is to right of the drone

.. figure:: plane_axis.png
    :alt: Plane axis
    :align: center
    
    Drone axis

According to how you mounted the autopilot board/IMU in the drone, the IMU axes are not necessarily aligned with the drone's axes.

Check if the axes are correct by watching the IMU_ACCEL message:

- Put your drone on its natural attitude. **az** value should be approx **-10**, **ax** and **ay** being around **0**.
- Nose down **ax** is **-10**, **ay** and **az** are **0**
- Right wing down, **ay** is **-10**, **ax** and **az** are **0**

If the signs are not correct (10 instead of -10), change them in the following lines :

.. code-block:: xml

  <section name="IMU" prefix="IMU_">
    ...
    <define name="ACCEL_X_SIGN" value="-1"/>
    <define name="ACCEL_Y_SIGN" value="1"/>
    <define name="ACCEL_Z_SIGN" value="-1"/>
    ...
  </section>

.. note::

    If the axis are not correct (e.g. X and Y should be swaped), you can switch them, however this is driver dependent. Here is an example for the Apogee autopilot, where X and Y are swaped:

    .. code-block:: xml

      <section name="IMU" prefix="IMU_">
        ...
        <define name="APOGEE_CHAN_X" value="1"/>
        <define name="APOGEE_CHAN_Y" value="0"/>
        <define name="APOGEE_CHAN_Z" value="2"/>
        ...
      </section>


You have to do the same thing for the GYRO signs. It is very likely that you will use the same signs as the ACCEL signs.

.. code-block:: xml

  <section name="IMU" prefix="IMU_">
    ...
    <define name="GYRO_P_SIGN" value="-1"/>
    <define name="GYRO_Q_SIGN" value="1"/>
    <define name="GYRO_R_SIGN" value="-1"/>
    ...
  </section>


To check gyro signs, watch the IMU_GYRO message:

- **gp** must be positive when banking to the right (gq and gr approx 0)
- **gq** must be positive when pitching up (gp and gr approx 0)
- **gr** must be positive when heading clockwise from top view (gq and gq approx 0)

.. note::

    The gyrometers measures rotation **speeds**, so if e.g. you bank the drone 45° right and stop, **gp** will increase, then come back to 0.

The resulting axes must form direct (right-handed) coordinates. That means that you will most probaly have a even number of changes: either two negative signs, or one negative sign and two axes swaped.

Finally, flash the drone with your modifications, then check the PFD. put the drone down and wait for 20-40s. If it turn, you have a bad setting. Then Check the directions of pitch up, pitch down, and rolls. For each check, rotate the drone by approx 20 degrees and wait. If the PFD move back, you probably miss a negative sign.


The IMU may not be perfectly aligned with the drone body. In this case, you can use the BODY_TO_IMU defines:

.. code-block:: xml

  <section name="IMU" prefix="IMU_">
    ...
    <define name="BODY_TO_IMU_PHI" value="0" unit="deg"/>
    <define name="BODY_TO_IMU_THETA" value="3.0" unit="deg"/>
    <define name="BODY_TO_IMU_PSI" value="0." unit="deg"/>
    ...
  </section>

- PHI is the roll axis (around X)
- THETA is along the pitch axis (around Y)
- PSI is along the yaw axis (around Z)

In the example above from a fixedwing, BODY_TO_IMU_THETA is set to 3 degrees for the drone to be slightly pitching up. 

