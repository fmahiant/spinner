Feedback
========

Introduction
------------

Feedback drivers are responsible of providing information of the rotor position
or speed. One of the core principles of FOC is the knowledge of the rotor
position, therefore, it is one of the core devices of the system. To be precise,
FOC depends on the knowledge of the electrical angle of the motor, which is
directly related to the rotor position via the number of pair poles.

There is a wide variety of feedback sensors. Their choice depends on the end
application or required control. For example, Halls may be a good choice for
speed control as detailed above. However, for accurate position control digital
encoders may be a better candidate.

Halls
*****

Hall sensors are a common type of feedback based on the `Hall effect`_. The
sensor is actually composed by three individual hall sensors equally distributed
in the distance of one electrical revolution. The combination of the three
output signals using the XOR function results in a square wave that provides an
electrical angle resolution of 60 degress (:numref:`feedback-halls`). Because of
their low resolution Hall sensors are frequently used for speed control. An
important characteristic of Hall sensors is that their position feedback is
absolute.

.. _feedback-halls:
.. figure:: images/halls.svg

   Hall sensors signals versus the motor electrical angle.

.. _Hall effect: https://en.wikipedia.org/wiki/Hall_effect_sensor

Encoders
********

Incremental A/B (quadrature) encoders provide two square waves in quadrature,
counted on every edge (4 counts per line). Their resolution is much higher
than Halls, but their position is relative: the electrical offset has to be
found after each power up (alignment, or an index pulse). Absolute angle
sensors (e.g. magnetic, with an analog or I2C output) give the position within
a turn directly; only the offset to the electrical angle is needed.

Sensorless
**********

Without a sensor, the rotor angle is estimated from the measured currents and
the applied voltages with a model of the motor (resistance, inductance, flux
linkage). The back-EMF is not observable at standstill: the motor is started in
open loop.

Selection and configuration
---------------------------

Devicetree only describes which feedback the board can provide (sensor
inputs, wiring): one node per feedback (``st,stm32-halls``,
``st,stm32-encoder``, ``spinner,analog-encoder-feedback``,
``spinner,as5600-feedback``, ``spinner,flux-observer``). The one in use is
selected at run time by the stored motor configuration (``fb/type``, see
:c:struct:`spinner_config`), together with the motor model and the feedback
settings. Drivers read their settings from the configuration when the loop
starts (:c:func:`feedback_reset`).

Hybrid: sensorless above a speed
--------------------------------

A sensor (``fb/type``: Halls, encoder, analog, AS5600) starts and runs the
motor at low speed, where a sensorless estimate is not reliable; the flux
observer (``fb/hs_type sensorless``) takes over at high speed, where coarse
or lagging sensors are at their worst. Both run on every regulation cycle:

- The observer skips its own startup (align, open-loop ramp). It is seeded
  with the sensor angle and speed (:c:func:`feedback_set_reference`), runs
  on its own, and is valid (``locked``) once it agrees with the sensor
  within 30 degrees and ``obs/lock_tol`` of the speed during ``obs/lock_ms``.
  It is seeded again when it drifts more than 60 degrees away (e.g. too
  slow for the observer).
- The control loop uses
  ``angle = sensor + w * (observer - sensor)`` (same for the speed). The
  weight ``w`` follows the sensor speed from 0 at
  ``fb/hs_rpm * (1 - fb/hs_band / 100)`` to 1 at ``fb/hs_rpm``, only while
  the observer is locked, and moves by at most 1 per ``obs/blend_ms``: the
  angle never steps, and the loop returns to the sensor when the speed drops
  or the observer loses lock.

The observer needs the motor model (``motor/rs``, ``motor/ls``,
``motor/flux``), the current full scale and ``motor/pole_pairs``, and shares
``fb/pll_bw`` with the sensor.

API
---

.. doxygengroup:: spinner_drivers_feedback

Implementations
---------------

.. toctree::
    :glob:

    impl/*
