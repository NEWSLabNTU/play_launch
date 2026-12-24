- **Fixed:** `lossless-runtime` no longer says a subscriber "never took" a
  sample it took late (#199). A sample settled while the run goes on is
  reported as not taken so many milliseconds after its publish, which is
  all the engine saw; "never took" is kept for a sample still untaken when
  the run ends and every ring has been drained.
