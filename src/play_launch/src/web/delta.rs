//! Changes between two JSON snapshots, for the SSE streams that send a whole
//! snapshot on every change (#272).
//!
//! A stream sends the full snapshot first, then `patch` events: a list of
//! `[path, value]` pairs, each setting the value at `path` (object keys and
//! array indices) in the last snapshot sent. Applying them in order gives the
//! new snapshot exactly, `null` values included, which a JSON Merge Patch
//! (RFC 7386) cannot do: it reads `null` as "delete". The client's half is
//! `assets/js/patch.js`. A new connection always starts with the full
//! snapshot, and an `EventSource` reconnects after any gap, so a client never
//! patches a snapshot it did not get.

use serde_json::Value;

/// One change: the value at a path.
pub type Set = (Vec<Value>, Value);

/// The sets that turn `old` into `new`. Objects with the same keys and
/// arrays of the same length are compared member by member; anything else
/// that differs is set whole.
pub fn diff(old: &Value, new: &Value) -> Vec<Set> {
    let mut out = Vec::new();
    let mut path = Vec::new();
    walk(old, new, &mut path, &mut out);
    out
}

fn walk(old: &Value, new: &Value, path: &mut Vec<Value>, out: &mut Vec<Set>) {
    if old == new {
        return;
    }
    match (old, new) {
        (Value::Object(a), Value::Object(b))
            if a.len() == b.len() && a.keys().all(|k| b.contains_key(k)) =>
        {
            for (k, v) in b {
                path.push(Value::String(k.clone()));
                walk(&a[k], v, path, out);
                path.pop();
            }
        }
        (Value::Array(a), Value::Array(b)) if a.len() == b.len() => {
            for (i, (x, y)) in a.iter().zip(b).enumerate() {
                path.push(Value::from(i));
                walk(x, y, path, out);
                path.pop();
            }
        }
        _ => out.push((path.clone(), new.clone())),
    }
}

/// `sets` applied to `doc`, as the client applies them.
#[cfg(test)]
pub fn apply(doc: &mut Value, sets: &[Set]) {
    for (path, value) in sets {
        let mut at = &mut *doc;
        for step in path {
            at = match step {
                Value::String(k) => &mut at[k.as_str()],
                Value::Number(i) => &mut at[i.as_u64().expect("an index") as usize],
                _ => unreachable!("a path holds keys and indices"),
            };
        }
        *at = value.clone();
    }
}

/// What a snapshot stream sends next: the full snapshot when there is no
/// earlier one or a patch would not be smaller, else the patch. `None` when
/// nothing changed.
pub enum Next {
    Full(String),
    Patch(String),
}

/// The next event for `new`, given the `last` snapshot sent, which it then
/// becomes.
pub fn next(last: &mut Option<Value>, new: Value) -> serde_json::Result<Option<Next>> {
    let out = match last.as_ref() {
        Some(old) => {
            let sets = diff(old, &new);
            if sets.is_empty() {
                None
            } else {
                let patch = serde_json::to_string(&sets)?;
                let full = serde_json::to_string(&new)?;
                Some(if patch.len() < full.len() {
                    Next::Patch(patch)
                } else {
                    Next::Full(full)
                })
            }
        }
        None => Some(Next::Full(serde_json::to_string(&new)?)),
    };
    *last = Some(new);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn round_trip(old: Value, new: Value) -> Vec<Set> {
        let sets = diff(&old, &new);
        let mut got = old;
        apply(&mut got, &sets);
        assert_eq!(got, new);
        sets
    }

    #[test]
    fn a_patch_sets_only_what_changed() {
        let old = json!({"t_ms": 1, "open": [{"key": "a", "last_seen_ms": 5, "detail": "long"}],
                         "params": {"x": [1, 2, 3]}});
        let new = json!({"t_ms": 2, "open": [{"key": "a", "last_seen_ms": 6, "detail": "long"}],
                         "params": {"x": [1, 2, 3]}});
        assert_eq!(
            round_trip(old, new),
            vec![
                (
                    vec![json!("open"), json!(0), json!("last_seen_ms")],
                    json!(6)
                ),
                (vec![json!("t_ms")], json!(2)),
            ]
        );
    }

    /// A `null`, a key that comes or goes, a list that grows or shrinks
    /// and a change of type all arrive exactly.
    #[test]
    fn nulls_new_keys_and_resized_lists_arrive_exactly() {
        round_trip(json!({"a": 1, "b": null}), json!({"a": null, "b": 2}));
        round_trip(json!({"a": 1}), json!({"a": 1, "b": 2}));
        round_trip(json!({"a": 1, "b": 2}), json!({"a": 1}));
        round_trip(json!({"l": [1, 2]}), json!({"l": [1, 2, 3]}));
        round_trip(json!({"l": [1, 2, 3]}), json!({"l": [3]}));
        round_trip(json!({"v": [1]}), json!({"v": {"x": 1}}));
        round_trip(json!({"a": 1}), json!([1]));
        assert!(diff(&json!({"a": [1]}), &json!({"a": [1]})).is_empty());
    }

    #[test]
    fn the_first_event_is_full_then_patches_then_nothing() {
        let mut last = None;
        let big = |t: u64| json!({"t_ms": t, "params": "x".repeat(500)});
        assert!(matches!(next(&mut last, big(1)), Ok(Some(Next::Full(_)))));
        match next(&mut last, big(2)) {
            Ok(Some(Next::Patch(p))) => assert_eq!(p, r#"[[["t_ms"],2]]"#),
            _ => panic!("a patch"),
        }
        assert!(matches!(next(&mut last, big(2)), Ok(None)));
        // Everything changed: the full snapshot is no larger, so it goes.
        assert!(matches!(
            next(&mut last, json!({"other": 1})),
            Ok(Some(Next::Full(_)))
        ));
    }
}
