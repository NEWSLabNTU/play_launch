- **Fixed:** an event chain's latency is timed from the first publish of the
  input stamp its output carries, not from the last. When an input topic
  publishes one stamp several times, the output answers all of them and must
  meet the first. Timed from the last, a late first output could pass, as
  Autoware's first trajectory after a route did (1.4 s read as 388 ms). Once
  an output has answered a stamp, a later publish of it starts a new instance.
  A fan-in chain follows the same rule on the input whose stamp the output
  carries (#363).
