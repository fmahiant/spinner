STM32 Halls
===========

The ``st,stm32-halls`` driver uses a timer with the Hall interface: its first
input is the XOR of the three Hall signals, and every edge captures the free
running counter (no interrupt). The regulation IRQ polls the Hall state on
every cycle and reads the edge time when the state changes.

Calibration
-----------

The angle of each Hall state is not assumed from the wiring: at the first
start without stored angles (``fb/hall1`` .. ``fb/hall6`` at -1), the current
vector is held at 0 degrees, then turned slowly by two electrical turns forward
and two backward. The rotor follows it, and the mean current angle seen in each
state, averaged over both directions so that the rotor lag cancels, is the
electrical angle of the state centre. Any order and polarity of the sensors
works. The calibration needs current: set a torque reference before
``cloop start``, or use speed mode (``cloop/iq_start``). ``config save`` keeps
the angles.

Running
-------

On an edge the rotor is at the boundary between two states, midway between
their centres. Between edges the angle is extrapolated at the speed measured
over the last electrical turn (up to six edges), never beyond the next
boundary; an overdue edge lowers the speed estimate. Without edges for 250 ms
the speed is zero and the angle is the centre of the current state.
