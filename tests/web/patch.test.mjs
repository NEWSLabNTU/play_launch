// A snapshot stream's patches (#272): applied in order, they give the new
// snapshot exactly, and copy only what is on a changed path.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { applyPatch, nextSnapshot } from '../../src/play_launch/src/web/assets/js/patch.js';

test('a patch sets values at paths, nulls included', () => {
    const old = { t_ms: 1, open: [{ key: 'a', last_seen_ms: 5 }], params: { x: [1, 2] }, b: 3 };
    const got = applyPatch(old, [[['open', 0, 'last_seen_ms'], 6], [['t_ms'], 2], [['b'], null]]);
    assert.deepEqual(got, { t_ms: 2, open: [{ key: 'a', last_seen_ms: 6 }], params: { x: [1, 2] }, b: null });
    assert.equal(old.t_ms, 1, 'the old snapshot is untouched');
    assert.equal(got.params, old.params, 'what is off the path keeps its identity');
    assert.notEqual(got.open, old.open, 'what is on it is a new object');
});

test('a whole value, a new key and the root can be set', () => {
    assert.deepEqual(applyPatch({ l: [1, 2] }, [[['l'], [3]]]), { l: [3] });
    assert.deepEqual(applyPatch({ a: 1 }, [[['b'], { c: 2 }]]), { a: 1, b: { c: 2 } });
    assert.deepEqual(applyPatch({ a: 1 }, [[[], [1]]]), [1]);
});

test('a patch that cannot be applied asks for a full snapshot', () => {
    const snap = { open: [{ key: 'a' }], t_ms: 1 };
    // Before any snapshot, not JSON, not a list, or a path through a value.
    assert.equal(nextSnapshot(null, '[[["t_ms"],2]]'), null);
    assert.equal(nextSnapshot(snap, 'not json'), null);
    assert.equal(nextSnapshot(snap, '{"t_ms":2}'), null);
    assert.equal(nextSnapshot(snap, '[[["t_ms","x"],2]]'), null);
    assert.equal(nextSnapshot(snap, '[[["gone","x"],2]]'), null);
    // One that applies gives the new snapshot.
    assert.deepEqual(nextSnapshot(snap, '[[["t_ms"],2]]'), { open: [{ key: 'a' }], t_ms: 2 });
});
