STM32 A/B encoder
=================

The ``st,stm32-encoder`` driver counts the A/B signals with a timer in
encoder mode (x4). The counter wraps every mechanical turn
(``4 x fb/enc_cpr`` counts), so that it reads as an angle within a turn. The
regulation IRQ samples it on every cycle and tracks it with a PLL
(``fb/pll_bw``), which filters the quantization and provides the speed.

The counter starts at an arbitrary position and the index is not used: the
electrical offset and the counting direction come from an alignment at the
first start after each boot (``fb/align_ms``), which also checks the pole
pairs. It needs current: set a torque reference before ``cloop start``, or use
speed mode.

The Hall and encoder drivers may share the same timer and pins (Hall/encoder
connector): the feedback selected by ``fb/type`` configures the timer when it
starts.
