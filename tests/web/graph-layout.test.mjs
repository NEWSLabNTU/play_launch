// Unit tests for the graph page's layout (graph-layout.js, phase 108): ELK
// over the scene, run in Node on the main thread (no Worker here).

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildScene } from '../../src/play_launch/src/web/assets/js/components/graph-model.js';
import { layoutScene, nodeSize } from '../../src/play_launch/src/web/assets/js/components/graph-layout.js';
import { snapshot, DEFAULT_OPTS } from './snapshot.mjs';

const inside = (inner, outer) =>
    inner.x - inner.w / 2 >= outer.x - outer.w / 2 - 0.5
    && inner.x + inner.w / 2 <= outer.x + outer.w / 2 + 0.5
    && inner.y - inner.h / 2 >= outer.y - outer.h / 2 - 0.5
    && inner.y + inner.h / 2 <= outer.y + outer.h / 2 + 0.5;

async function laidOut(opts = {}, collapsed = []) {
    const scene = buildScene(snapshot(), { ...DEFAULT_OPTS, ...opts }, new Set(collapsed));
    return { scene, ...(await layoutScene(scene)) };
}

test('every drawn element has a finite position', async () => {
    const { scene, pos } = await laidOut({ services: true });
    const ids = [
        ...scene.groups.keys(), ...scene.nodes.keys(), ...scene.channels.keys(),
        ...[...scene.nodes.values()].flatMap(n => n.ports.map(p => p.id)),
    ];
    for (const id of ids) {
        const p = pos.get(id);
        assert.ok(p, 'no position for ' + id);
        for (const k of ['x', 'y', 'w', 'h']) assert.ok(Number.isFinite(p[k]), id + '.' + k);
    }
});

test('a node is as large as its size says, and sits inside its group', async () => {
    const { scene, pos } = await laidOut({ services: true });
    for (const n of scene.nodes.values()) {
        const p = pos.get(n.id);
        const { w, h } = nodeSize(n);
        assert.equal(p.w, w, n.id);
        assert.equal(p.h, h, n.id);
        if (n.parent) assert.ok(inside(p, pos.get(n.parent)), n.id + ' outside ' + n.parent);
    }
    for (const g of scene.groups.values()) {
        if (g.parent) assert.ok(inside(pos.get(g.id), pos.get(g.parent)), g.id + ' outside ' + g.parent);
    }
    for (const c of scene.channels.values()) {
        if (c.parent) assert.ok(inside(pos.get(c.id), pos.get(c.parent)), c.id + ' outside ' + c.parent);
    }
});

test('inputs on the left edge of their node, outputs on the right', async () => {
    const { scene, pos } = await laidOut({ services: true });
    let seen = 0;
    for (const n of scene.nodes.values()) {
        const box = pos.get(n.id);
        for (const port of n.ports) {
            const p = pos.get(port.id);
            const left = box.x - box.w / 2;
            const right = box.x + box.w / 2;
            if (port.side === 'in') assert.ok(Math.abs(p.x + p.w / 2 - left) <= p.w, port.id + ' not on the left');
            else assert.ok(Math.abs(p.x - p.w / 2 - right) <= p.w, port.id + ' not on the right');
            seen++;
        }
    }
    assert.ok(seen >= 8, 'ports laid out: ' + seen);
});

test('every edge is routed from its source to its target', async () => {
    const { scene, pos, routes } = await laidOut({ services: true });
    assert.ok(scene.edges.size > 0);
    for (const e of scene.edges.values()) {
        const r = routes.get(e.id);
        assert.ok(r && r.length >= 2, 'no route for ' + e.id);
        const near = (pt, id) => {
            const b = pos.get(id);
            return Math.abs(pt.x - b.x) <= b.w / 2 + 1 && Math.abs(pt.y - b.y) <= b.h / 2 + 1;
        };
        assert.ok(near(r[0], e.source), e.id + ' does not start at ' + e.source);
        assert.ok(near(r[r.length - 1], e.target), e.id + ' does not end at ' + e.target);
    }
});

test('collapsed groups lay out as boxes', async () => {
    const { scene, pos, routes } = await laidOut({}, ['g:ns:/ge', 'g:ns:/other']);
    assert.equal(scene.groups.size, 2);
    for (const id of scene.groups.keys()) assert.ok(pos.get(id).w > 0);
    assert.equal(routes.size, 1);
});
