- **Fixed:** `on-timeout-runtime` reported every `{ reaction: <chain> }`
  violated on a real run, whatever the chain published (#187): the client
  names its chain as the contract wrote it (`sys.horn`), the model keys
  event chains by scope (`<launch file>/sys.horn`), so the lookup found no
  outputs and no output could ever fall within R. The chain is now found
  under its scope; where it cannot be told (none, or one in several
  scopes) the reaction is unverified, never violated. The violation names
  the chain, its outputs and R, and two warnings no longer carry a run of
  spaces mid-sentence. Two real-run tests show both sides: a reaction that
  never comes is violated, one whose output is published is unverified,
  never passed (nothing links a client's give-up to a later publish).
