// graph-model.js — the v2 graph snapshot as a scene to draw (phase 108).
//
// Pure: no Cytoscape, no Preact. The snapshot (`GET /api/graph`, version 2)
// is node-centred; this module decides what is visible (hidden and infra
// names, services, actions, collapsed groups) and produces:
//
//   groups   — namespace boxes, and container boxes inside them
//   nodes    — ROS nodes, each with ports: inputs on the left (subscriptions,
//              service and action servers), outputs on the right
//              (publications, service and action clients)
//   channels — one small vertex per topic, service or action
//   edges    — output port -> channel -> input port
//
// A collapsed group is drawn as one box; edges from inside it attach to the
// box, and a channel whose every endpoint is inside it is not drawn.

/** Kinds of channel, with the endpoint lists on each side. */
const CHANNEL_KINDS = {
    topic: { out: 'publishers', in: 'subscribers' },
    service: { out: 'clients', in: 'servers' },
    action: { out: 'action_clients', in: 'action_servers' },
};

/** Namespace of a FQN: "/a/b/node" → "/a/b". */
export function getNamespace(fqn) {
    const idx = fqn.lastIndexOf('/');
    return idx <= 0 ? '/' : fqn.substring(0, idx);
}

/** Last segment of a name: "/a/b/node" → "node". */
export function getShortName(fqn) {
    return fqn.substring(fqn.lastIndexOf('/') + 1);
}

/** "/a/b" → ["/", "/a", "/a/b"]. */
export function namespaceLevels(ns) {
    const levels = ['/'];
    let acc = '';
    for (const p of ns.split('/').filter(Boolean)) {
        acc += '/' + p;
        levels.push(acc);
    }
    return levels;
}

export const nsGroupId = (ns) => 'g:ns:' + ns;
export const containerGroupId = (fqn) => 'g:c:' + fqn;
export const nodeId = (fqn) => 'n:' + fqn;
export const channelId = (kind, name) => 'ch:' + kind + ':' + name;
const portId = (fqn, side, kind, name) => 'p:' + side + ':' + kind + ':' + name + '|' + fqn;

/** Index the snapshot's lists by name. */
export function indexSnapshot(snap) {
    const byName = (list) => new Map((list || []).map(x => [x.name, x]));
    return {
        nodes: new Map((snap?.nodes || []).map(n => [n.fqn, n])),
        topic: byName(snap?.topics),
        service: byName(snap?.services),
        action: byName(snap?.actions),
    };
}

/** Whether a channel is shown under the given options. */
export function channelVisible(kind, entry, opts) {
    if (!entry) return false;
    if (kind === 'service' && !opts.services) return false;
    if (kind === 'action' && !opts.actions) return false;
    if (entry.hidden && !opts.hidden) return false;
    if (entry.infra && !opts.infra) return false;
    return true;
}

/** Whether a node is shown: play_launch's own node and helper nodes (tf2's
 *  transform listeners) only with infra on. */
export function nodeVisible(node, opts) {
    return (node.role !== 'own' && node.role !== 'helper') || opts.infra;
}

/**
 * The group a node sits in: its container's box when it is a composable
 * whose container is on the graph, else its namespace.
 */
function homeGroup(node, idx) {
    if (node.container && idx.nodes.has(node.container)) {
        return containerGroupId(node.container);
    }
    return nsGroupId(getNamespace(node.fqn));
}

/**
 * Build the scene.
 * @param {object} snap      GraphSnapshot v2
 * @param {object} opts      { hidden, infra, services, actions, unused }
 * @param {Set<string>} collapsed  group ids drawn as one box
 */
export function buildScene(snap, opts, collapsed) {
    const idx = indexSnapshot(snap);
    const groups = new Map();   // id -> group
    const nodes = new Map();    // id -> node
    const channels = new Map(); // id -> channel
    const edges = new Map();    // id -> edge

    const visibleNodes = (snap?.nodes || []).filter(n => nodeVisible(n, opts));
    const containerFqns = new Set();
    for (const n of visibleNodes) {
        if (n.container && idx.nodes.has(n.container)) containerFqns.add(n.container);
    }
    for (const n of visibleNodes) {
        if (n.role === 'container') containerFqns.add(n.fqn);
    }

    // Groups: every namespace level of every node, and container boxes.
    const ensureNs = (ns) => {
        for (const level of namespaceLevels(ns)) {
            const id = nsGroupId(level);
            if (groups.has(id)) continue;
            const parentNs = level === '/' ? null : getNamespace(level);
            groups.set(id, {
                id, kind: 'namespace', name: level,
                label: level === '/' ? '/' : getShortName(level),
                parent: parentNs == null ? null : nsGroupId(parentNs),
                members: 0,
            });
        }
    };
    for (const n of visibleNodes) ensureNs(getNamespace(n.fqn));
    for (const c of containerFqns) {
        ensureNs(getNamespace(c));
        const id = containerGroupId(c);
        groups.set(id, {
            id, kind: 'container', name: c, label: getShortName(c),
            parent: nsGroupId(getNamespace(c)), members: 0,
            node: idx.nodes.get(c) || null,
        });
    }

    // The outermost collapsed ancestor of a group (itself included), or null.
    const collapsedAncestor = (gid) => {
        let found = null;
        for (let g = gid; g; g = groups.get(g)?.parent) {
            if (collapsed.has(g)) found = g;
        }
        return found;
    };

    // Where a node's endpoints attach: its port, the container box (a
    // container's own endpoints), or the collapsed box hiding it.
    const ownerOf = new Map(); // fqn -> { vertex, group, collapsedInto }
    for (const n of visibleNodes) {
        const isContainer = containerFqns.has(n.fqn);
        const group = isContainer ? containerGroupId(n.fqn) : homeGroup(n, idx);
        const hiddenIn = collapsedAncestor(isContainer ? groups.get(group).parent : group)
            || (isContainer && collapsed.has(group) ? group : null);
        ownerOf.set(n.fqn, { node: n, isContainer, group, hiddenIn });
        for (let g = group; g; g = groups.get(g)?.parent) groups.get(g).members++;
    }

    // Nodes (not containers: a container is its box).
    for (const [fqn, o] of ownerOf) {
        if (o.isContainer || o.hiddenIn) continue;
        nodes.set(nodeId(fqn), {
            id: nodeId(fqn), fqn, label: getShortName(fqn), parent: o.group,
            role: o.node.role, memberId: o.node.member_id, matchedBy: o.node.matched_by,
            duplicate: o.node.duplicate, ports: [],
        });
    }

    // Where an endpoint of `fqn` attaches, creating its port when needed.
    const attach = (fqn, side, kind, name) => {
        const o = ownerOf.get(fqn);
        if (!o) return null;
        if (o.hiddenIn) return { vertex: o.hiddenIn, group: groups.get(o.hiddenIn).parent };
        if (o.isContainer) return { vertex: o.group, group: groups.get(o.group).parent };
        const node = nodes.get(nodeId(fqn));
        const id = portId(fqn, side, kind, name);
        // The port is made when an edge to it is kept (`addPort`).
        return { vertex: id, group: node.parent, port: { id, side, kind, name, node: node.id, parent: node.parent } };
    };
    const addPort = (port) => {
        if (!port) return;
        const node = nodes.get(port.node);
        if (!node.ports.some(p => p.id === port.id)) node.ports.push(port);
    };

    // Lowest common ancestor of two groups.
    const ancestors = (gid) => {
        const out = [];
        for (let g = gid; g; g = groups.get(g)?.parent) out.push(g);
        return out;
    };
    const lca = (gids) => {
        if (gids.length === 0) return nsGroupId('/');
        let common = ancestors(gids[0]);
        for (const g of gids.slice(1)) {
            const set = new Set(ancestors(g));
            common = common.filter(x => set.has(x));
        }
        return common[0] || nsGroupId('/');
    };

    for (const kind of Object.keys(CHANNEL_KINDS)) {
        const list = kind === 'topic' ? snap?.topics : kind === 'service' ? snap?.services : snap?.actions;
        for (const entry of list || []) {
            if (!channelVisible(kind, entry, opts)) continue;
            const listOf = (side) => kind === 'topic'
                ? (side === 'out' ? entry.publishers : entry.subscribers).map(e => ({ fqn: e.node, ep: e }))
                : (side === 'out' ? entry.clients : entry.servers).map(fqn => ({ fqn, ep: null }));
            const ends = [];
            for (const side of ['out', 'in']) {
                for (const { fqn, ep } of listOf(side)) {
                    const at = attach(fqn, side, kind, entry.name);
                    if (at) ends.push({ side, fqn, ep, ...at });
                }
            }
            if (ends.length === 0) continue;
            // An output nobody takes (most are debug topics) only with
            // `unused` on. An input nobody feeds stays: that is a fault.
            if (!opts.unused && !ends.some(e => e.side === 'in')) continue;
            // Every endpoint folded into one collapsed box: internal, not drawn.
            const vertices = new Set(ends.map(e => e.vertex));
            if (vertices.size === 1 && collapsed.has([...vertices][0])) continue;
            // Every endpoint folded into collapsed boxes: no vertex, one
            // bundled edge per pair of boxes it connects.
            if (ends.every(e => collapsed.has(e.vertex))) {
                const outs = ends.filter(e => e.side === 'out');
                const ins = ends.filter(e => e.side === 'in');
                const status = kind === 'topic' ? (entry.traffic?.status || null) : null;
                for (const o of new Set(outs.map(e => e.vertex))) {
                    for (const i of new Set(ins.map(e => e.vertex))) {
                        if (o === i) continue;
                        const id = 'b:' + o + '>' + i;
                        const b = edges.get(id) || {
                            id, kind: 'bundle', channel: null, side: 'bundle', source: o, target: i,
                            node: null, traffic: null, measured: !!snap?.traffic, count: 0,
                            names: [], rate: 0, status: null,
                        };
                        b.count++;
                        b.names.push(entry.name);
                        b.rate += outs.filter(e => e.vertex === o)
                            .reduce((a, e) => a + (e.ep?.traffic?.rate_hz || 0), 0);
                        b.status = worstStatus(b.status, status);
                        edges.set(id, b);
                    }
                }
                continue;
            }

            const parent = lca(ends.map(e => e.group));
            const cid = channelId(kind, entry.name);
            channels.set(cid, {
                id: cid, kind, name: entry.name, label: getShortName(entry.name), parent,
                status: kind === 'topic' ? (entry.traffic?.status || null) : null,
                rate: entry.traffic?.publish_rate_hz ?? null,
                outs: ends.filter(e => e.side === 'out').length,
                ins: ends.filter(e => e.side === 'in').length,
            });
            for (const e of ends) {
                addPort(e.port);
                const id = 'e:' + e.side + ':' + e.vertex + '|' + cid;
                const existing = edges.get(id);
                if (existing) {
                    // Several endpoints folded into one collapsed box.
                    existing.count++;
                    existing.traffic = mergeTraffic(existing.traffic, e.ep?.traffic);
                    continue;
                }
                edges.set(id, {
                    id, kind, channel: cid, side: e.side,
                    source: e.side === 'out' ? e.vertex : cid,
                    target: e.side === 'out' ? cid : e.vertex,
                    node: e.fqn,
                    traffic: e.ep?.traffic || null,
                    measured: !!snap?.traffic && kind === 'topic',
                    count: 1,
                });
            }
        }
    }

    // A namespace with nothing to show (all its nodes hidden) is dropped,
    // innermost first.
    const used = new Set();
    const mark = (gid) => { for (let g = gid; g; g = groups.get(g)?.parent) used.add(g); };
    for (const n of nodes.values()) mark(n.parent);
    for (const c of channels.values()) mark(c.parent);
    for (const g of groups.values()) if (g.kind === 'container') mark(g.id);
    for (const o of ownerOf.values()) if (o.hiddenIn) mark(o.hiddenIn);
    for (const id of [...groups.keys()]) if (!used.has(id)) groups.delete(id);

    // Children of a collapsed group are not drawn. Decided before deleting
    // any, since the walk up the parents reads the groups being deleted.
    const inside = [];
    for (const [id, g] of groups) {
        g.collapsed = collapsed.has(id);
        if (g.parent && collapsedAncestor(g.parent)) inside.push(id);
    }
    for (const id of inside) groups.delete(id);
    for (const [id, c] of channels) {
        if (!groups.has(c.parent)) channels.delete(id);
    }
    for (const [id, e] of edges) {
        if (e.kind === 'bundle') {
            if (!groups.has(e.source) || !groups.has(e.target)) edges.delete(id);
        } else if (!channels.has(e.channel)) {
            edges.delete(id);
        }
    }

    // The root namespace is the canvas, not a box.
    const root = nsGroupId('/');
    if (groups.has(root) && !collapsed.has(root)) {
        groups.delete(root);
        const lift = (x) => { if (x.parent === root) x.parent = null; };
        for (const g of groups.values()) lift(g);
        for (const n of nodes.values()) {
            lift(n);
            for (const p of n.ports) lift(p);
        }
        for (const c of channels.values()) lift(c);
    }

    for (const n of nodes.values()) {
        n.ports.sort((a, b) => a.kind.localeCompare(b.kind) || a.name.localeCompare(b.name));
    }
    return { groups, nodes, channels, edges };
}

const STATUS_RANK = { flowing: 1, silent: 0, warning: 2, incompatible: 3 };

/** The worse of two traffic states; `null` is unmeasured. */
export function worstStatus(a, b) {
    if (a == null) return b;
    if (b == null) return a;
    return (STATUS_RANK[b] ?? 0) > (STATUS_RANK[a] ?? 0) ? b : a;
}

function mergeTraffic(a, b) {
    if (!a) return b || null;
    if (!b) return a;
    return {
        rate_hz: a.rate_hz + b.rate_hz,
        messages: a.messages + b.messages,
        since_last_s: Math.min(a.since_last_s ?? Infinity, b.since_last_s ?? Infinity),
        latency_p95_ms: Math.max(a.latency_p95_ms ?? -Infinity, b.latency_p95_ms ?? -Infinity),
        flags: [...a.flags, ...b.flags],
    };
}

/** A flag that colours an edge. A take deficit does not: on a big system it
 *  is mostly a depth-1 subscriber polling the latest value (the Entities
 *  page says so), and it would colour most edges. It stays in the panel. */
export function isWarning(flag) {
    return flag.code !== 'take_deficit';
}

/** The traffic state of one endpoint, for its edge's colour. */
export function endpointStatus(traffic, measured) {
    if (!measured) return 'unmeasured';
    if (!traffic) return 'unmeasured';
    const kinds = new Set((traffic.flags || []).filter(isWarning).map(f => f.kind));
    if (kinds.has('incompatible') || kinds.has('confirmed')) return 'incompatible';
    if (kinds.has('advisory') || kinds.has('stale')) return 'warning';
    if (traffic.rate_hz > 0) return 'flowing';
    return 'silent';
}

/** "12.3 Hz", "0.5 Hz", "—". */
export function formatRate(hz) {
    if (hz == null) return '—';
    if (hz >= 100) return hz.toFixed(0) + ' Hz';
    if (hz >= 10) return hz.toFixed(1) + ' Hz';
    return hz.toFixed(2) + ' Hz';
}

/** The nodes a member is (normally one). */
export function nodesOfMember(snap, memberId) {
    return (snap?.nodes || []).filter(n => n.member_id === memberId && n.role !== 'helper');
}

/** Endpoint names of a set of nodes, grouped as `ros2 node info` groups them. */
export function endpointsOf(nodes) {
    const sections = {
        publishers: new Set(), subscribers: new Set(),
        servers: new Set(), clients: new Set(),
        action_servers: new Set(), action_clients: new Set(),
    };
    for (const n of nodes) {
        for (const key of Object.keys(sections)) {
            for (const name of n.endpoints[key] || []) sections[key].add(name);
        }
    }
    const out = {};
    for (const [k, v] of Object.entries(sections)) out[k] = [...v].sort();
    return out;
}

/**
 * Per-member endpoint counts from the snapshot, keyed by member id, for the
 * node cards. Hidden names and infrastructure (rosout, parameter events and
 * services, tf, clock, diagnostics) are not counted, as the Topics tab does
 * not show them by default, nor are helper nodes. `dangling`: a topic of the
 * node with nobody on the other side.
 * @returns {Map<string, {pub: number, sub: number, srv: number, dangling: number}>}
 */
export function endpointCounts(snap) {
    if (!snap || !snap.nodes) return new Map();
    const topics = new Map((snap.topics || []).map(t => [t.name, t]));
    const services = new Map((snap.services || []).map(s => [s.name, s]));
    const plain = (e) => e && !e.hidden && !e.infra;

    const counts = new Map();
    for (const node of snap.nodes) {
        if (!node.member_id || node.role === 'helper') continue;
        if (!counts.has(node.member_id)) counts.set(node.member_id, { pub: 0, sub: 0, srv: 0, dangling: 0 });
        const c = counts.get(node.member_id);
        for (const name of node.endpoints.publishers) {
            const t = topics.get(name);
            if (!plain(t)) continue;
            c.pub++;
            if (t.subscribers.length === 0) c.dangling++;
        }
        for (const name of node.endpoints.subscribers) {
            const t = topics.get(name);
            if (!plain(t)) continue;
            c.sub++;
            if (t.publishers.length === 0) c.dangling++;
        }
        for (const name of node.endpoints.servers) {
            if (plain(services.get(name))) c.srv++;
        }
    }
    return counts;
}
