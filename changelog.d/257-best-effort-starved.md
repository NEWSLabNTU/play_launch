- **Added:** best-effort starvation is named before and during a run (#257).
  With the host's limit on real-time work read (`--host`), `check --explain`
  reports a CPU whose real-time work can fill a period while the limit is off
  (`best-effort-starved`), one where that is not known for a missing cost
  (`best-effort-share-unbounded`), and, with the limit on, one where it
  engages and cuts a real-time node short (`rt-throttle-engages`). On a run
  with a real-time plan the Health page reports a best-effort node's thread
  that waited to run for most of 5 s and barely ran (`be_starved`), or that
  the check cannot run on this kernel (`be_starvation_unwatched`).
