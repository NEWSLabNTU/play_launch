// The client's half of a snapshot stream's `patch` events (#272; the
// server's half is `web/delta.rs`). A patch is a list of `[path, value]`
// pairs, each setting the value at `path` (object keys and array indices)
// in the snapshot last received. Every object and array on a changed path
// is copied, so a component that compares by identity sees the change, and
// everything off the path keeps its identity.

/** `doc` with `sets` applied; `doc` itself is not changed. */
export function applyPatch(doc, sets) {
    let out = doc;
    for (const [path, value] of sets) {
        out = setAt(out, path, 0, value);
    }
    return out;
}

function setAt(node, path, i, value) {
    if (i === path.length) return value;
    const step = path[i];
    const copy = Array.isArray(node) ? node.slice() : { ...node };
    copy[step] = setAt(node[step], path, i + 1, value);
    return copy;
}
