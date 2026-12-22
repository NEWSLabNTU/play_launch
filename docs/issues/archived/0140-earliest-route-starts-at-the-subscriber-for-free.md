---
id: 140
title: "On an earliest route the input's own transport is not charged"
status: resolved
type: bug
severity: medium
---

# 0140 - An earliest route starts at the subscriber for free

**Repo:** `play_launch` (`src/ros-launch-resolve/resolve/src/ros/manifest_graph.rs`,
`critical_path_with`), and `ros-launch-manifest`'s `derive`, which has the same
rule (v0.3.54).

A chain starts at the publication of its input. Both the publisher and the
subscribers of that topic are start points, since the publisher may be outside
the scope. When it is inside, a subscriber is reached two ways: from the
publisher, at the cost of the link, and by starting there, at no cost. A latest
route takes the larger, which is right. An earliest route takes the smaller, so
the link is never charged.

Measured on `sched_rta`'s test contract with `brake` also taking `/scan`: with
`route: earliest` and a stated 1 ms link the chain totals 11 ms on the route
`[/brake]`, which is brake's response alone; it should be 12 ms from `/lidar`.
The result is too small, in `chain-latency` and in `chain-response-time`. An
unstated link can go unnamed the same way.

Expected: a path that the input's publisher reaches inside the scope has no
free start. The rule is stated in rlm, so it changes there first, and both
follow.

**Fix** (rlm v0.3.65, which changed `derive` first, and the same rule here).
An input published inside the scope starts the chain at that publication. A
subscriber the input triggers is then not a start: it is reached over its link
(`subgraph_for_scope_path`, `published_inside`). A cached input is still a
start, since its read is no edge of the triggered search, and it begins with
its link's transport (`ScopeSubgraph::source_delay`). Test:
`an_input_published_in_the_scope_is_charged_its_link_on_either_route` (12 ms on
both routes; 11 ms with both changes reverted).

The same release fixed the other way an earliest route came out too short
(rlm #71): a value read from a cache counts from the slowest branch that wrote
it, wherever those branches met. Both searches here (`critical_path_with` and
`loop_route`) now go through one function, `longest_or_first`, which is
derive's rule of the same name; the four tests beside the one above are
derive's, with derive's answers.
