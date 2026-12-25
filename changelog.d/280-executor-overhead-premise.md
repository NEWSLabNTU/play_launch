- **Changed:** `check --explain` says of every response-time bound, a proved one too, that
  it takes the stated costs to include the executor's own work until the next callback
  (#280). A budget from `play_launch measure` leaves out all or part of that work, and
  what a callback that a message triggers does after its publish.
