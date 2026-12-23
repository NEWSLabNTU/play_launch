# Phase 108: The graph view, rewritten

> **Tracked in GitHub:** [#58](https://github.com/nano-ros-project/play_launch/issues/58). Remaining work and its status live there, not in this doc.

**Status:** W1 and W2 done (2026-12-19); W3 partly.
**Prior work:** phase 25 (topic introspection, the current graph view),
phase 24 (node FQN map), phase 105 (web UI hardening), the Entities page
(`interception/live.rs`), issue #0017 (an unnamed node's key is not its ROS
name).

Paths below are relative to `src/play_launch/src/` unless they start with
`docs/` or `tests/`.

## Why

The user asked for four things the graph view does not do: each node's
endpoints, ROS containers with the nodes loaded into them, each node's
state, and the traffic on each topic edge. They also reported that the
endpoint listing disagrees with `ros2 node info`.

A live comparison on 2026-12-19 (one container with two composables, an
unnamed node, a remapped listener, an action server, a service server;
`ros2 node info` beside `/api/nodes/<id>/topics` and `/api/graph`) found
five causes:

1. **An unnamed node lists nothing.** `talker` started without `name=` is
   keyed `/gc/talker-1` (#0017), the FQN map holds that key, and rcl knows
   no such node, so the by-node queries return empty sets. The interceptor
   knows the real name (`LiveRow { node, member }`), and nothing on the web
   side reads it. The Parameters tab has the same hole.
2. **Actions show as their parts.** `ros2 node info` lists one action
   server, `/gc/fibonacci`; the web lists `_action/send_goal`,
   `_action/cancel_goal`, `_action/get_result`, `_action/feedback`,
   `_action/status`.
3. **Hidden names are listed.** The CLI hides any name with a segment that
   starts with `_` unless `--include-hidden`; the web lists
   `_container/load_node` and `_container/component_events`.
4. **Parameter services are dropped** (`rcl_interfaces/srv/*`) where the
   CLI lists all six. Deliberate, but unlabelled.
5. **Services have no endpoints in the graph snapshot.**
   `build_graph_snapshot` leaves every `servers`/`clients` empty, and the
   node Topics tab derives its lists from that snapshot, so it never shows
   a service at all.

The view itself: nodes grouped by namespace only, a composable has no tie
to its container, one edge per (publisher, subscriber) pair with the topics
merged into a label, no ports, no traffic. About 40% of its 3,300 lines
work around overlap and edge routing that a port-aware layered layout does
by itself.

## Decisions (2026-12-19, by the user)

- A topic is a small vertex: publisher ports, then the topic, then
  subscriber ports.
- Grouping is namespace, then container: collapsible namespace boxes, and a
  container box holding its composables inside its namespace.
- Cytoscape and ELK stay (both vendored; ELK's layered algorithm supports
  ports and compound nodes).

## Design

### One snapshot, node-centred (`GET /api/graph`, `version: 2`)

```text
GraphSnapshot {
  version: 2,
  t_ms,
  traffic: bool,             // interception data joined in
  nodes:    [GraphNode],
  topics:   [TopicGraph],
  services: [ServiceGraph],
  actions:  [ActionGraph],
}
GraphNode {
  fqn,                       // the ROS name, as `ros2 node list`
  member_id?,                // the play_launch member it is
  matched_by,                // fqn_map | interception | namespace | none
  role,                      // process | container | composable | own | foreign
  container?,                // a composable's container FQN
  duplicate,                 // two nodes share this name
  endpoints: { publishers, subscribers, servers, clients,
               action_servers, action_clients }   // names only
}
TopicGraph   { name, types, hidden, infra, publishers: [Endpoint],
               subscribers: [Endpoint], traffic? }
Endpoint     { node, qos?, traffic? }
ServiceGraph { name, types, hidden, infra, servers: [fqn], clients: [fqn] }
ActionGraph  { name, types, servers: [fqn], clients: [fqn] }
```

- **One read.** Node names; per topic, the endpoint infos (for QoS); per
  node, the service servers and clients (rcl has no by-service query on
  Humble). Built on `spawn_blocking`, as now.
- **Actions** are reassembled the way `ros2 node info` reports them: a
  server of `<a>/_action/send_goal` makes `<a>` an action server, a client
  of it an action client; the type is the service type less `_SendGoal`.
  The parts stay in `topics`/`services`, marked hidden.
- **Hidden** is rclpy's rule (`topic_or_service_is_hidden`): any segment
  starting with `_`. **Infra** is `/rosout`, `/parameter_events`, `/clock`
  and the `rcl_interfaces/srv/*` parameter services. Both are flags; the
  client filters. Nothing is dropped server side, so a "show hidden" view
  equals `ros2 node info --include-hidden`.
- **Matching a node to a member**, in order: the FQN map (named nodes,
  containers, loaded composables); the interceptor's `(member, node)`
  pairs, for a member whose key is not a ROS name; else, per namespace,
  when exactly one unnamed member and exactly one unclaimed node remain,
  pair them and say so (`matched_by: namespace`). Never more than that:
  two candidates are left unmatched, not guessed. The same resolution
  answers `/api/nodes/<id>/topics` and the Parameters tab.
- **State** is not in the snapshot: the client joins `member_id` to the
  member store, which SSE keeps live. A node with no member is `foreign`
  (or `own`, play_launch's node) and drawn as such.
- **Traffic** comes from the Entities snapshot when interception is on,
  joined by (node FQN, topic, direction): per endpoint the 10 s rate,
  seconds since the last message, delivery latency p95, and the Entities
  flags; per topic the summed publish rate and a status, `flowing`,
  `silent`, `warning` (any flag), or `incompatible` (a QoS flag). Without
  interception `traffic` is `false` and the view says so instead of
  drawing every edge as silent.
- `/api/nodes/<id>/topics` becomes the same node's slice of the snapshot,
  so the tab and the graph cannot disagree.

### The view

- Compound nodes: namespace (collapsible), inside it a container box with
  its composables; processes sit directly in their namespace.
- A node's endpoints are ELK ports with a fixed side, inputs on the left
  (subscriptions, service and action servers) and outputs on the right
  (publications, service and action clients), so a request flows left to
  right like data. (The first draft put service clients on the left; that
  draws every call against the layout's direction.)
- A topic is a dot with one edge from each publisher port and one to each
  subscriber port; services and actions the same, in their own colour and
  off by default.
- Node border is state (running, loading, failed, stopped, not ours); edge
  width is rate, colour is status, dashed where no traffic data exists.
- Hidden and infra toggles; the selection panel shows a node's endpoints
  as `ros2 node info` would, a topic's endpoints with QoS and traffic.

## Work items

- **W1, backend.** `ros/graph_builder.rs` v2 snapshot; member matching;
  traffic join; `/api/nodes/<id>/topics` from the snapshot; Parameters tab
  resolution. Tests: unit tests for hidden/infra, action reassembly and
  matching; an integration test on `tests/fixtures/simple_test` comparing
  the API with `ros2 node info` for every node of a launch with an unnamed
  node, a composable, an action server and a service server.
- **W2, frontend.** Rewrite of `GraphView.js` and the `graph-*.js` modules
  on the v2 snapshot; `GraphPanel.js` and `TopicsTab.js` read the node's
  endpoints from the snapshot.
- **W3, measure.** Autoware under `observable`: snapshot build time, page
  render time, and the graph's own CPU in the self-cost log, against the
  current view.

## What was built (2026-12-19)

W1 and W2 as designed, with four additions found on Autoware's planning
simulator (136 nodes, 563 topics, 783 services):

- **Helper nodes.** tf2_ros's `TransformListener` creates a node of its own,
  `transform_listener_impl_<address>`, in the process that uses it; Autoware
  has 17. A process with one made the interceptor match ambiguous (two nodes),
  so the process's real node went unmatched (`simple_planning_simulator`
  among them). `graph_builder::is_helper` names them; they are never a
  member's node, are drawn only with Infra on (`role: helper`), and belong
  to the member whose process created them. All 136 nodes are matched now.
- **Bundled edges.** With top-level namespaces collapsed (the default above
  60 nodes), a topic whose every endpoint is folded into collapsed boxes
  has no vertex; one edge per pair of boxes carries the topic count, the
  summed rate and the worst status.
- **Unused outputs** (off by default): a topic with publishers and no
  subscriber is not drawn, which takes `behavior_path_planner` from 109
  ports to 41. A subscription with no publisher is always drawn: that is
  the remap fault worth seeing.
- **A take deficit does not colour an edge.** On a big system it is mostly a
  depth-1 subscriber polling the latest value (the Entities page says so)
  and it coloured most edges orange; it stays listed in the panel.

The parameter calls reach an unnamed node by its real name too
(`web::handlers::unnamed_fqn`): the FQN map holds its launch key.

Tests (the coverage gaps closed the same day):

- `tests/tests/graph_endpoints.rs`, two runs of `graph_endpoints.launch.xml`.
  With interception off: every node's six lists against
  `ros2 node info --include-hidden`, every `/ge/` topic's publishers and
  subscribers, with reliability and durability, against
  `ros2 topic info -v`, each service and action entry against the node
  lists (Humble's CLI has no `service info`), no traffic on any topic, and
  the unnamed node's slice and parameters. With interception on: both 1 Hz
  talkers and the listener's take rate on their endpoints, `/ge/chatter`
  flowing at 2 Hz and `/ge/remapped_chatter` silent, then the page itself,
  opened in headless Chrome by `tests/web/graph_render.mjs` (boxes, the
  composables inside the container box, member state, ports on the right
  side of their node, topic vertices with their status, the edges through
  them, nothing hidden or infra drawn by default, no console error). It
  prints `SKIP:` and checks no page where there is no Chrome (`CHROME`
  names one).
- `tests/web/` (`node --test`, run by `just check-web-ui`): the scene
  (`graph-model.js`: groups, ports, channels, filters, collapse and
  bundles, traffic status), the node cards' counts (`endpointCounts`, moved
  there out of `store.js`, which cannot load outside a browser) and the
  layout (`graph-layout.js` under ELK in Node: sizes, containment, port
  sides, edge routes).
- Negative controls, each failing the test named: action reassembly
  disabled; every topic endpoint reported `volatile` (the topic
  comparison); a flowing topic reported silent (the traffic run); the page
  drawing every node's state as unknown (the render check); the edge routes
  not relative to the root, the port sides swapped, a take deficit
  colouring an edge, the unused-output rule inverted, and infra counted on
  the node cards (the unit tests).
- Headless Chrome on a desktop session waited out D-Bus's 25 s reply
  timeout before its first request, in about two runs of three, so the
  script starts it with no D-Bus (0.3 s).

### W3, measured so far

- `/api/graph` on Autoware: 40 ms, 970 KB, fetched every 10 s while a page
  that shows it is open.
- ELK on the whole Autoware graph expanded: about 5.4 s (in the layout
  worker; the toolbar says "laying out"). The collapsed default (9 nodes,
  11 topic vertices, 65 edges) builds its scene in 1-9 ms and lays out in
  60-150 ms, measured in Node on the same snapshot.
- Not done: the page's render time and the self-cost log against the old
  view.
