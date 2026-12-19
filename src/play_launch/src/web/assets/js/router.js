// URL routing and history (phase 105 W5; Back steps through the UI since
// 2026-12-19). The page and what is selected on it live in the hash,
// `#/<view>` or `#/<view>/<selection>`, so a reload keeps them and a link
// opens them. Side-effect module — import to activate.
//
// Every change a user makes to what the page shows is one history entry:
// the page, the selection (a member, a graph element, a launch-tree scope or
// node), a panel opening or closing, and a graph box or launch-tree scope
// expanded or collapsed. Back restores the previous state, Forward the next.
// The whole state rides in `history.state`; the hash carries the part a
// link needs, and a hash typed by hand (no `history.state`) is applied as
// before.
//
// Changes that come in a burst (a jump expands the boxes hiding a node,
// selects it and opens the panel; a touch tap opens the panel after the
// double-tap window) are one step: a change within `COALESCE_MS` of the
// last one replaces its entry instead of adding one.

import { effect, batch } from './vendor/signals.module.js';
import {
    currentView, selectedNode, nodePanelOpen, graphSelectedElement, graphPanelOpen,
    graphCollapsed, launchTreeSelection, launchTreeExpanded,
} from './store.js';

const VIEWS = new Set([
    'health', 'nodes', 'graph', 'launch-tree', 'entities', 'chains', 'diagnostics',
]);

/** Pages whose node panel shows `selectedNode`. */
const MEMBER_VIEWS = new Set(['nodes', 'entities']);

/** Changes closer together than this are one history step. */
const COALESCE_MS = 600;

/** `{view, member}` from a hash; `view` null when it names no page.
 *  `member` is the rest of the hash, decoded: a member id on the node
 *  pages, `<type>:<id>` on the graph and launch-tree pages. */
export function parseHash(hash) {
    const parts = (hash || '').replace(/^#\/?/, '').split('/');
    const view = VIEWS.has(parts[0]) ? parts[0] : null;
    let member = null;
    if (view && parts.length > 1 && parts[1]) {
        try {
            member = decodeURIComponent(parts.slice(1).join('/'));
        } catch (_) {
            member = null;
        }
    }
    return { view, member };
}

/** The hash for a page and an optional selection. */
export function formatHash(view, member) {
    return '#/' + view + (member ? '/' + encodeURIComponent(member) : '');
}

/** A graph selection as the hash writes it, `<type>:<id>`. */
export function graphSelectionKey(sel) {
    return sel ? sel.type + ':' + sel.id : null;
}

/** A graph selection from its hash key, as far as the key can say: a
 *  group's and a bundle's details are filled in when the graph draws. */
export function graphSelectionFromKey(key) {
    const i = key ? key.indexOf(':') : -1;
    if (i <= 0) return null;
    const type = key.slice(0, i);
    const id = key.slice(i + 1);
    if (type === 'node') return { type, id, data: { fqn: id } };
    if (type === 'group') {
        const m = id.match(/^g:(ns|c):(.*)$/);
        if (!m) return null;
        return { type, id, data: { kind: m[1] === 'c' ? 'container' : 'namespace', name: m[2] } };
    }
    if (type === 'topic' || type === 'service' || type === 'action') {
        return { type, id, data: { kind: type, name: id } };
    }
    return null;
}

function launchKey(sel) {
    if (!sel) return null;
    return sel.type === 'scope' ? 'scope:' + sel.id : 'node:' + sel.name;
}

function launchFromKey(key) {
    if (!key) return null;
    if (key.startsWith('scope:')) {
        const id = Number(key.slice(6));
        return Number.isFinite(id) ? { type: 'scope', id } : null;
    }
    if (key.startsWith('node:')) return { type: 'node', name: key.slice(5) };
    return null;
}

/** Everything Back restores, read from the store. */
function snapshot() {
    const collapsed = graphCollapsed.value;
    return {
        view: currentView.value,
        member: selectedNode.value,
        nodePanel: nodePanelOpen.value,
        graphSel: graphSelectedElement.value,
        graphPanel: graphPanelOpen.value,
        collapsed: collapsed ? [...collapsed].sort() : null,
        launchSel: launchTreeSelection.value,
        launchExpanded: [...launchTreeExpanded.value].sort((a, b) => a - b),
    };
}

/** What makes two snapshots one state. */
function keyOf(s) {
    return JSON.stringify([
        s.view, s.nodePanel ? s.member : null, s.nodePanel,
        graphSelectionKey(s.graphSel), s.graphPanel, s.collapsed,
        launchKey(s.launchSel), s.launchExpanded,
    ]);
}

/** The hash a snapshot shows. */
function hashOf(s) {
    let sel = null;
    if (MEMBER_VIEWS.has(s.view) && s.nodePanel) sel = s.member;
    else if (s.view === 'graph' && s.graphPanel) sel = graphSelectionKey(s.graphSel);
    else if (s.view === 'launch-tree') sel = launchKey(s.launchSel);
    return formatHash(s.view, sel);
}

/** Put a snapshot back in the store. */
function restore(s) {
    batch(() => {
        currentView.value = s.view;
        selectedNode.value = s.member;
        nodePanelOpen.value = s.nodePanel;
        graphSelectedElement.value = s.graphSel;
        graphPanelOpen.value = s.graphPanel;
        // Before the first snapshot `collapsed` is null, and the graph picks
        // its first collapse itself: a restored null keeps that choice.
        if (s.collapsed) graphCollapsed.value = new Set(s.collapsed);
        launchTreeSelection.value = s.launchSel;
        launchTreeExpanded.value = new Set(s.launchExpanded);
    });
}

/** Apply a hash that has no history state (typed, or a link). */
function applyHash() {
    const { view, member } = parseHash(window.location.hash);
    if (!view) return;
    batch(() => {
        currentView.value = view;
        if (MEMBER_VIEWS.has(view)) {
            if (member) selectedNode.value = member;
            nodePanelOpen.value = !!member;
        } else if (view === 'graph') {
            const sel = graphSelectionFromKey(member);
            graphSelectedElement.value = sel;
            graphPanelOpen.value = !!sel;
        } else if (view === 'launch-tree') {
            launchTreeSelection.value = launchFromKey(member);
        }
    });
}

let lastKey = null;
let lastPush = 0;

applyHash();
lastKey = keyOf(snapshot());
window.history.replaceState(snapshot(), '', hashOf(snapshot()));

window.addEventListener('popstate', (e) => {
    if (e.state && e.state.view) {
        lastKey = keyOf(e.state);
        lastPush = 0;
        restore(e.state);
    } else {
        applyHash();
        lastKey = keyOf(snapshot());
        window.history.replaceState(snapshot(), '', hashOf(snapshot()));
    }
});

effect(() => {
    const s = snapshot();
    const key = keyOf(s);
    if (key === lastKey) return;
    const hash = hashOf(s);
    const now = Date.now();
    // The graph's first collapse is the page settling, not a user's step.
    const settling = lastKey !== null && JSON.parse(lastKey)[5] === null && s.collapsed !== null;
    if (settling || now - lastPush < COALESCE_MS) {
        window.history.replaceState(s, '', hash);
    } else {
        window.history.pushState(s, '', hash);
        lastPush = now;
    }
    lastKey = key;
});
