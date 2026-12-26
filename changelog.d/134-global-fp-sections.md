- **Added:** `check` bounds threads free on several CPUs under global fixed
  priority with the kernel's sections that no thread preempts
  (`kernel_blocking`, `interrupts_off_max`) counted, instead of leaving the
  cluster unbounded (#134). It follows Thekkilakattil et al.'s eager-preemption
  analysis (RTNS 2015, Theorem 4.1): up to one section per CPU as a thread
  becomes ready, and one per other CPU each time it is preempted. A middleware
  lock still leaves a cluster unbounded, with the reason named: a thread can
  wait for a lock held on another CPU. Eager preemption is an assumed premise,
  printed with each such bound and in `check --explain`; Linux's push and pull
  only approximate it (#407).
