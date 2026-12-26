- **Added:** the Health page reports a real-time callback that published more than one message in
  a run on a topic a real-time node reads (`rt_sent_several`, #393). `check --explain` takes a
  run to publish one, and now says so. `callbacks.json` has the topic, how many runs did it and
  the most messages in one run (`sent_several`). `premises.json` has it as
  `single_publish`, so `check --against` no longer calls a bound proved for a run that broke it,
  or for one recorded before this version.
