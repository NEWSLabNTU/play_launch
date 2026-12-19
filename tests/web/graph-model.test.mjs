// Unit tests for the graph page's scene (graph-model.js, phase 108).
// Run: `node --test tests/web/` (part of `just check-web-ui`).

import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
    buildScene, endpointCounts, endpointStatus, worstStatus, isWarning,
    nodesOfMember, endpointsOf, namespaceLevels, getNamespace, formatRate,
} from '../../src/play_launch/src/web/assets/js/components/graph-model.js';
import { snapshot, DEFAULT_OPTS } from './snapshot.mjs';

const scene = (opts = {}, collapsed = []) =>
    buildScene(snapshot(), { ...DEFAULT_OPTS, ...opts }, new Set(collapsed));
const portIds = (s, fqn) => s.nodes.get('n:' + fqn).ports.map(p => p.id).sort();

test('namespace helpers', () => {
    assert.equal(getNamespace('/a/b/n'), '/a/b');
    assert.equal(getNamespace('/n'), '/');
    assert.deepEqual(namespaceLevels('/a/b'), ['/', '/a', '/a/b']);
    assert.equal(formatRate(null), '—');
    assert.equal(formatRate(2), '2.00 Hz');
    assert.equal(formatRate(150), '150 Hz');
});

test('groups: namespace boxes, a container box inside its namespace, no root box', () => {
    const s = scene();
    assert.deepEqual([...s.groups.keys()].sort(), ['g:c:/ge/ge_container', 'g:ns:/ge', 'g:ns:/other']);
    assert.equal(s.groups.get('g:ns:/ge').parent, null);
    assert.equal(s.groups.get('g:c:/ge/ge_container').parent, 'g:ns:/ge');
    assert.equal(s.groups.get('g:c:/ge/ge_container').kind, 'container');
});

test('nodes: a container is its box, composables sit in it, own and helper nodes are infra', () => {
    const s = scene();
    assert.ok(!s.nodes.has('n:/ge/ge_container'));
    assert.equal(s.nodes.get('n:/ge/ctalker').parent, 'g:c:/ge/ge_container');
    assert.equal(s.nodes.get('n:/ge/clistener').parent, 'g:c:/ge/ge_container');
    assert.equal(s.nodes.get('n:/ge/talker').parent, 'g:ns:/ge');
    assert.equal(s.nodes.get('n:/ge/talker').memberId, 'node:/ge/talker-1');
    assert.ok(!s.nodes.has('n:/play_launch_1234'));
    assert.ok(!s.nodes.has('n:/ge/transform_listener_impl_5f2a'));
    const all = scene({ infra: true });
    assert.ok(all.nodes.has('n:/play_launch_1234'));
    assert.ok(all.nodes.has('n:/ge/transform_listener_impl_5f2a'));
});

test('ports: inputs and outputs by kind, only for drawn channels', () => {
    const s = scene({ services: true });
    assert.deepEqual(portIds(s, '/ge/talker'), ['p:out:topic:/ge/chatter|/ge/talker']);
    assert.deepEqual(portIds(s, '/ge/clistener'), [
        'p:in:topic:/ge/chatter|/ge/clistener',
        'p:in:topic:/ge/internal|/ge/clistener',
    ]);
    assert.deepEqual(portIds(s, '/ge/fib_server'), ['p:in:action:/ge/fibonacci|/ge/fib_server']);
    assert.deepEqual(portIds(s, '/ge/adder'), ['p:in:service:/ge/add_two_ints|/ge/adder']);
    assert.deepEqual(portIds(s, '/other/cmd'), [
        'p:in:topic:/ge/chatter|/other/cmd',
        'p:out:service:/ge/add_two_ints|/other/cmd',
    ]);
    for (const n of s.nodes.values()) {
        for (const p of n.ports) {
            const inputKinds = p.side === 'in';
            assert.ok(['in', 'out'].includes(p.side));
            assert.equal(p.node, n.id);
            assert.equal(p.parent, n.parent);
            // Each port has exactly one edge.
            const touching = [...s.edges.values()].filter(e => e.source === p.id || e.target === p.id);
            assert.equal(touching.length, 1, p.id);
            assert.equal(touching[0][inputKinds ? 'target' : 'source'], p.id);
        }
    }
});

test('channels: one vertex per topic, placed in the lowest common group', () => {
    const s = scene();
    const chatter = s.channels.get('ch:topic:/ge/chatter');
    // Endpoints in /ge, the container and /other: the common ancestor is the
    // canvas.
    assert.equal(chatter.parent, null);
    assert.equal(chatter.outs, 2);
    assert.equal(chatter.ins, 2);
    assert.equal(chatter.status, 'flowing');
    assert.equal(chatter.rate, 2);
    assert.equal(s.channels.get('ch:topic:/ge/internal').parent, 'g:c:/ge/ge_container');
    const edges = [...s.edges.values()].filter(e => e.channel === 'ch:topic:/ge/chatter');
    assert.equal(edges.length, 4);
    assert.ok(edges.every(e => e.measured));
});

test('filters: hidden, infra, services, actions and unused outputs', () => {
    const s = scene();
    const names = (sc) => [...sc.channels.keys()].sort();
    assert.deepEqual(names(s), [
        'ch:action:/ge/fibonacci',
        'ch:topic:/ge/chatter',
        'ch:topic:/ge/internal',
        // An input nobody feeds is kept: that is a fault worth seeing.
        'ch:topic:/ge/remapped_chatter',
    ]);
    assert.ok(names(scene({ hidden: true })).includes('ch:topic:/ge/_hidden'));
    assert.ok(names(scene({ infra: true })).includes('ch:topic:/rosout'));
    assert.ok(names(scene({ unused: true })).includes('ch:topic:/ge/debug'));
    assert.ok(!names(scene({ actions: false })).includes('ch:action:/ge/fibonacci'));
    const svc = names(scene({ services: true }));
    assert.ok(svc.includes('ch:service:/ge/add_two_ints'));
    // An infra service needs infra on as well; a hidden one, hidden.
    assert.ok(!svc.includes('ch:service:/ge/talker/describe_parameters'));
    assert.ok(names(scene({ services: true, infra: true })).includes('ch:service:/ge/talker/describe_parameters'));
    assert.ok(!svc.includes('ch:service:/ge/ge_container/_container/load_node'));
});

test('a namespace with nothing to show is dropped', () => {
    const snap = snapshot();
    snap.nodes = snap.nodes.filter(n => n.fqn !== '/other/cmd');
    const s = buildScene(snap, DEFAULT_OPTS, new Set());
    assert.ok(!s.groups.has('g:ns:/other'));
});

test('a collapsed container: composables gone, edges attach to its box, internal topics not drawn', () => {
    const s = scene({}, ['g:c:/ge/ge_container']);
    assert.ok(!s.nodes.has('n:/ge/ctalker'));
    assert.ok(!s.nodes.has('n:/ge/clistener'));
    assert.ok(s.groups.get('g:c:/ge/ge_container').collapsed);
    assert.ok(!s.channels.has('ch:topic:/ge/internal'));
    const fromBox = [...s.edges.values()].filter(e => e.source === 'g:c:/ge/ge_container' || e.target === 'g:c:/ge/ge_container');
    // ctalker's output and clistener's input on /ge/chatter, one edge each.
    assert.equal(fromBox.length, 2);
    assert.ok(fromBox.every(e => e.channel === 'ch:topic:/ge/chatter'));
});

test('collapsed namespaces: their contents are gone, a crossing topic is one bundle', () => {
    const s = scene({}, ['g:ns:/ge', 'g:ns:/other']);
    assert.equal(s.nodes.size, 0);
    assert.equal(s.channels.size, 0);
    assert.ok(!s.groups.has('g:c:/ge/ge_container'));
    assert.equal(s.groups.get('g:ns:/ge').members, 7);
    const bundles = [...s.edges.values()];
    assert.equal(bundles.length, 1);
    assert.equal(bundles[0].kind, 'bundle');
    assert.equal(bundles[0].source, 'g:ns:/ge');
    assert.equal(bundles[0].target, 'g:ns:/other');
    assert.deepEqual(bundles[0].names, ['/ge/chatter']);
    assert.equal(bundles[0].rate, 2);
    assert.equal(bundles[0].status, 'flowing');
});

test('unmeasured: no traffic, no status, edges marked unmeasured', () => {
    const s = buildScene(snapshot({ measured: false }), DEFAULT_OPTS, new Set());
    assert.equal(s.channels.get('ch:topic:/ge/chatter').status, null);
    for (const e of s.edges.values()) {
        assert.equal(e.measured, false);
        assert.equal(endpointStatus(e.traffic, e.measured), 'unmeasured');
    }
});

test('traffic status: flags, take deficit, rates', () => {
    const t = (rate, flags = []) => ({ rate_hz: rate, flags });
    assert.equal(endpointStatus(t(1), false), 'unmeasured');
    assert.equal(endpointStatus(null, true), 'unmeasured');
    assert.equal(endpointStatus(t(1), true), 'flowing');
    assert.equal(endpointStatus(t(0), true), 'silent');
    const deficit = { kind: 'advisory', code: 'take_deficit', message: '' };
    assert.equal(isWarning(deficit), false);
    assert.equal(endpointStatus(t(1, [deficit]), true), 'flowing');
    assert.equal(endpointStatus(t(1, [{ kind: 'advisory', code: 'late', message: '' }]), true), 'warning');
    assert.equal(endpointStatus(t(1, [{ kind: 'stale', code: 'stale', message: '' }]), true), 'warning');
    assert.equal(endpointStatus(t(1, [{ kind: 'incompatible', code: 'qos', message: '' }]), true), 'incompatible');
    assert.equal(endpointStatus(t(1, [{ kind: 'confirmed', code: 'qos', message: '' }]), true), 'incompatible');
    assert.equal(worstStatus(null, 'silent'), 'silent');
    assert.equal(worstStatus('flowing', null), 'flowing');
    assert.equal(worstStatus('silent', 'flowing'), 'flowing');
    assert.equal(worstStatus('flowing', 'warning'), 'warning');
    assert.equal(worstStatus('incompatible', 'warning'), 'incompatible');
});

test('node cards: endpoint counts skip hidden, infra and helpers, and count dangling ends', () => {
    const c = endpointCounts(snapshot());
    assert.deepEqual(c.get('node:/ge/talker-1'), { pub: 2, sub: 0, srv: 0, dangling: 1 });
    assert.deepEqual(c.get('composable:/ge/ctalker'), { pub: 2, sub: 0, srv: 0, dangling: 0 });
    assert.deepEqual(c.get('composable:/ge/clistener'), { pub: 0, sub: 2, srv: 0, dangling: 0 });
    assert.deepEqual(c.get('node:/ge/named_listener'), { pub: 0, sub: 1, srv: 0, dangling: 1 });
    assert.deepEqual(c.get('node:/ge/adder'), { pub: 0, sub: 0, srv: 1, dangling: 0 });
    assert.deepEqual(c.get('node:/ge/ge_container'), { pub: 0, sub: 0, srv: 0, dangling: 0 });
    assert.ok(![...c.keys()].includes(null));
    assert.equal(endpointCounts(null).size, 0);
});

test("a member's nodes and their endpoints as ros2 node info groups them", () => {
    const snap = snapshot();
    snap.nodes.find(n => n.fqn === '/ge/transform_listener_impl_5f2a').member_id = 'node:/ge/talker-1';
    const ns = nodesOfMember(snap, 'node:/ge/talker-1');
    assert.deepEqual(ns.map(n => n.fqn), ['/ge/talker']);
    assert.deepEqual(endpointsOf(ns), {
        publishers: ['/ge/chatter', '/ge/debug', '/rosout'],
        subscribers: [], servers: ['/ge/talker/describe_parameters'], clients: [],
        action_servers: [], action_clients: [],
    });
});
