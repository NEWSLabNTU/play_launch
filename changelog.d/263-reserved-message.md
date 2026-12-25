- **Added:** a node under `reservations: required` whose callback a message
  releases has a response time (#263). It holds the wait for the thread that
  receives the message, which is not reserved and runs below every
  reservation. That wait can be longer than the reservation's deadline.
