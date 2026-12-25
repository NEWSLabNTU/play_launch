- **Added:** `check` states composables that share a real-time container's thread as a
  certificate for rlm's Lean checker (#234). Their response times can now be proved, where
  every callback in the container is periodic and no other thread has its priority. They
  were only bounded before.
