- **Fixed:** eight messages printed a run of 14 to 22 spaces in the middle
  of a sentence, where a string literal was continued onto the next source
  line without a trailing `\`: the `--enforce-rules` no-event-source
  refusal and warning, a `cwd` that is not a directory, three Host checks
  on the Health page, two `SCHED_DEADLINE` admission messages, and two
  `on-timeout-runtime` messages. `just check` (`check-terms`) now fails on
  a run of eight or more spaces inside a product string literal, with a
  self-test.
