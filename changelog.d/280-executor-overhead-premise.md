- **Changed:** `check --explain` says of every response-time bound, a proved one too, that
  it takes the stated costs to include the executor's own work until the next callback
  (#280). A budget from `play_launch measure` holds that work only up to the executor's
  next wait.
