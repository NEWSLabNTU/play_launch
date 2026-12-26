- **Fixed:** the response-time analysis counted the time a message is on its way as if it took
  the CPU, once for every run of the callback it releases (#359). On a busy CPU the times came
  out many times too long, and some plans got none. The runs of a callback that is alone on its
  thread are counted one by one now, with what follows its messages counted only for the runs
  that sent them.
