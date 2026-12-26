- **Added:** the Health page reports a real-time callback that took a message after one its sender
  published later (`rt_out_of_order`). `check --explain` counts a callback's runs in the order sent
  (#359), and calls this premise monitored now. `callbacks.json` has how many messages were judged,
  and `premises.json` has the outcome as `message_order`. `check --against` names it for the times
  that rest on it where a run does not show it, also when events were lost.
