// The client's half of a snapshot stream's `patch` events (#272; the
// server's half is `web/delta.rs`). A patch is a list of `[path, value]`
// pairs, each setting the value at `path` (object keys and array indices)
// in the snapshot last received. Every object and array on a changed path
// is copied, so a component that compares by identity sees the change, and
// everything off the path keeps its identity.

/** `doc` with `sets` applied; `doc` itself is not changed. Throws when a
 *  path runs through something that is not an object or an array, which
 *  means the patch was not made against `doc`. */
export function applyPatch(doc, sets) {
    if (!Array.isArray(sets)) throw new TypeError('a patch is a list of [path, value]');
    let out = doc;
    for (const [path, value] of sets) {
        out = setAt(out, path, 0, value);
    }
    return out;
}

function setAt(node, path, i, value) {
    if (i === path.length) return value;
    if (node === null || typeof node !== 'object') {
        throw new TypeError('patch path ' + JSON.stringify(path) + ' runs through a ' + (node === null ? 'null' : typeof node));
    }
    const step = path[i];
    const copy = Array.isArray(node) ? node.slice() : { ...node };
    copy[step] = setAt(node[step], path, i + 1, value);
    return copy;
}

/**
 * The snapshot a `patch` event's text makes of `current`, or `null` when it
 * cannot be applied: no snapshot yet, text that is not JSON, or a patch made
 * against another snapshot. On `null` the stream must reopen, which starts
 * with a full snapshot; logging and carrying on would leave the page showing
 * stale data with nothing to say so.
 */
export function nextSnapshot(current, text) {
    if (current == null) return null;
    try {
        return applyPatch(current, JSON.parse(text));
    } catch (_) {
        return null;
    }
}
