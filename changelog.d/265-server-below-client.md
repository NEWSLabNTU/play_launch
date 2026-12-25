- **Added:** `check` and `launch` warn when a real-time node waits for a service of a
  node that is less urgent, is not real-time, or is in no contract
  (`server-below-client`, #265). A client whose contract does not say whether it waits
  gets an info.
- **Fixed:** a node whose contract says it waits for a service inside a callback (`call:
  blocking`) no longer has a response-time bound, nor has a less urgent node on its CPU
  (#265). The wait was left out, so the bound was too low and could be called proved.
