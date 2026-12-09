Current Loop
============

The current control loop is the component responsible of controlling the
inverter input by providing the control signals in the :math:`\alpha,\beta`
space. These are used by the SV-PWM driver to generate the PWM signals as well
as adjust the current sampling time. The current loop makes use of the estimated phase
currents, :math:`\hat{i}_a,~\hat{i}_b`, and the estimated electrical angle,
:math:`\hat{\theta}` to apply the principles of Field Oriented Control (FOC).
:numref:`cloop-schematic` shows a block diagram that illustrates how all the
components are connected.

.. _cloop-schematic:
.. figure:: images/cloop-only-schematic.svg

   Current loop (highlighted blocks)

Speed loop and voltage limit
----------------------------

The optional speed loop sets the :math:`i_q` reference with a PI controller
(``cloop/speed_kp``, ``cloop/speed_ki``, limited to ``cloop/iq_max``). When
the speed reference is above what the bus voltage allows, the current loop
saturates the voltage and :math:`i_q` stays well below its reference. The
speed loop then limits its output and integrator to the measured
:math:`i_q` plus 10 % of ``cloop/iq_max`` (``cloop status``: "voltage
limited"): the voltage stays saturated, so the top speed is unchanged, but no
current that cannot flow is stored in the integrator. Without this, a later
speed decrease first unwinds it and then overshoots into braking, which
returns energy to the supply and raises the bus voltage.

Power stage trip
----------------

Power stage protections (over-current, under-voltage, thermal, depending on
the board) are wired to the timer break inputs: a break turns the PWM outputs
off by hardware, until the next start. The loop checks for it on every cycle
(:c:func:`svpwm_get_faults`), then stops and reports it: ``cloop status``
prints a ``fault:`` line with the break input, and the stream state is
``fault``. ``cloop start`` clears it (and trips again at once if the
protection is still active).

Turn pulse and home
-------------------

With a ``spinner,turn-pulse`` devicetree node (``CONFIG_SPINNER_CLOOP_TURN_PULSE``),
the loop follows the rotor mechanical position and drives an output pulse
(``pulse/width_us``) each time the rotor passes
``pulse/offset`` degrees from home, in either direction. A 18 degree hysteresis
stops a rotor that rests on the offset from producing repeated pulses. The
IHM07M1 and IHM16M1 shields put the output on CN10 pin 22 (PB2) and the home
input on CN10 pin 12 (PA12, internal pull-up). PA12 is a dedicated pin,
separate from the Hall/encoder connector, so it works with every feedback.
(IHM16M1 also wires H1/H2/H3 to CN10 pins 4/6/2, for NUCLEO-F030R8: do not
use those.)

The source of the position depends on the feedback:

- feedback with a measured angle (encoder, analog, AS5600): the sensor angle.
  The position also follows the shaft while the loop is stopped (the encoder
  counter must have been set up by one start since boot). Positive direction
  is the sensor counting direction.
- Halls, sensorless: the electrical angle divided by ``motor/pole_pairs``,
  integrated only while the loop runs. The position stays valid after a
  homing move that ends at standstill, as long as the shaft is not moved by
  hand. Positive direction is electrical rotation.

Homing move: ``pulse home`` sets the speed reference to ``pulse/home_rpm``
(mechanical, the sign gives the direction) and starts the loop if it is
stopped. It then waits for the active edge (``pulse/home_edge``) of the home
input. Edges count only once the feedback is valid: after the encoder
alignment, and after the sensorless startup. The edge sets home (0 degrees), then:

- ``pulse/home_end stop`` (default): the speed loop decelerates to standstill
  (``cloop/speed_acc``), then the loop stops;
- ``pulse/home_end run``: the motor keeps running at the homing speed. Use it
  with sensorless feedback: its position is lost when the loop stops, and
  ``pulse/home_rpm`` must be above the observer hand-over speed.

Without an edge within ``pulse/home_ms`` (counted from the start, alignment
and sensorless startup included), the motor decelerates and stops, and the
command reports a timeout. ``pulse home cancel`` stops the move, as does
``cloop stop``. The result is printed on the shell that started the move.

- ``pulse home set [deg]``: the current position becomes ``deg`` (default 0),
  with no move.
- ``pulse status``: position, home, pulse count (and late pulses), edge
  timing, home input level, edges and homing state.
- ``pulse/home_mode``: ``cmd`` (default) uses the input during homing moves
  only. ``every`` also sets home on every edge outside a move, while the
  position is followed (re-zeroes slip, e.g. sensorless). ``off`` ignores
  the input.

Home is stored as ``pulse/home``, the raw position at 0 degrees. ``config save``
keeps it, which is meaningful across power cycles only for absolute sensors
(analog, AS5600).

Edge timing: with a ``timer`` in the node (TIM6 on the shields above), each
control cycle predicts from the speed when the rotor crosses the offset within
the next 1.5 cycles and starts the timer for that time. The timer interrupt,
a zero-latency interrupt above the regulation one
(``CONFIG_ZERO_LATENCY_LEVELS`` 2), drives the edge and then the exact pulse
width. Measured with sensorless feedback at 3000 rpm: 1 us peak-to-peak
against an external once-per-turn reference, instead of 34 us. A crossing the
prediction missed (speed near zero, sudden speed change) gives a pulse at
once, counted as late in ``pulse status``. The pulse angle error is then the
speed estimate error over at most 1.5 cycles, plus the feedback's own delay.

Without a timer, the edges come from the regulation interrupt: the jitter is
one PWM period (33 us at 30 kHz, i.e. 1.2 degrees at 6000 rpm) and the width
is rounded up to PWM periods. The home position is latched in the home input
interrupt either way.

API
---

.. doxygengroup:: spinner_lib_control_cloop

.. doxygengroup:: spinner_lib_control_turn_pulse
