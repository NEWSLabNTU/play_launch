// GraphView — the ROS graph, node by node (phase 108,
// docs/roadmap/phase-108-graph-view-v2.md).
//
// Namespace boxes hold container boxes, which hold the composables loaded
// into them. A node's endpoints are ports (inputs left, outputs right); a
// topic, service or action is a small vertex between them. Node borders are
// the member's state, edges the interceptor's traffic on that endpoint.
//
// graph-model.js turns the snapshot into a scene, graph-layout.js lays it
// out with ELK, and this component draws it with Cytoscape as a preset
// layout: Cytoscape does no layout of its own. A snapshot that changes only
// states or traffic updates element data in place; one that changes the
// structure is laid out again, keeping the viewport.

import { useState, useEffect, useRef, useMemo, useCallback } from '../vendor/hooks.module.js';
import { html } from '../html.js';
import cytoscape from '../vendor/cytoscape.esm.min.js';
import {
    graphSnapshot, nodes, graphPanelOpen, getStatusString, currentView,
    graphSelectedElement, theme, graphCollapsed,
} from '../store.js';
import {
    buildScene, endpointStatus, formatRate, getNamespace, namespaceLevels,
    nsGroupId, containerGroupId, nodeId, channelId, indexSnapshot,
} from './graph-model.js';
import { layoutScene, nodeSize, collapsedSize } from './graph-layout.js';
import { getCyStyle } from './graph-styles.js';

const OPTS_KEY = 'graph.options';
const DEFAULT_OPTS = { hidden: false, infra: false, services: false, actions: true, unused: false, labels: true };
/** Above this many nodes, the first view starts with top-level namespaces collapsed. */
const COLLAPSE_ABOVE = 60;

function loadOpts() {
    try {
        return { ...DEFAULT_OPTS, ...JSON.parse(localStorage.getItem(OPTS_KEY) || '{}') };
    } catch {
        return { ...DEFAULT_OPTS };
    }
}

const isDarkTheme = () => document.documentElement.getAttribute('data-theme') === 'dark';

/** The member state of each node FQN, from the live member store. */
function stateOf(node, nodesMap) {
    if (node.role === 'foreign' || node.role === 'own') return node.role;
    if (!node.memberId) return 'unknown';
    return getStatusString(nodesMap.get(node.memberId)?.status);
}

/** Cytoscape elements for a scene; positions from the layout. */
function toElements(scene, layout, nodesMap, opts) {
    const positions = layout.pos;
    const els = [];
    const depthOf = (g) => {
        let d = 0;
        for (let p = g.parent; p; p = scene.groups.get(p)?.parent) d++;
        return d;
    };
    for (const g of scene.groups.values()) {
        const pos = positions.get(g.id);
        const data = {
            id: g.id, kind: g.kind, name: g.name, depth: depthOf(g),
            title: g.collapsed ? '▸ ' + g.label + ' (' + g.members + ')' : g.label,
        };
        if (g.parent) data.parent = g.parent;
        if (g.collapsed) Object.assign(data, collapsedSize(g));
        els.push({
            group: 'nodes', data,
            position: g.collapsed && pos ? { x: pos.x, y: pos.y } : undefined,
            classes: 'group ' + g.kind + (g.collapsed ? ' collapsed' : ''),
        });
    }
    for (const n of scene.nodes.values()) {
        const pos = positions.get(n.id);
        const state = stateOf(n, nodesMap);
        /** @type {Record<string, any>} */
        const data = { id: n.id, fqn: n.fqn, label: n.label, memberId: n.memberId, role: n.role, state, ...nodeSize(n) };
        if (n.parent) data.parent = n.parent;
        els.push({
            group: 'nodes', data, position: pos ? { x: pos.x, y: pos.y } : undefined,
            classes: 'ros ' + n.role + ' state-' + state,
        });
        for (const p of n.ports) {
            const pp = positions.get(p.id);
            const pdata = { id: p.id, kind: p.kind, name: p.name, side: p.side, node: n.id, fqn: n.fqn };
            if (p.parent) pdata.parent = p.parent;
            els.push({
                group: 'nodes', data: pdata, position: pp ? { x: pp.x, y: pp.y } : undefined,
                classes: 'port ' + p.kind + ' ' + p.side, grabbable: false,
            });
        }
    }
    for (const c of scene.channels.values()) {
        const pos = positions.get(c.id);
        const data = { id: c.id, kind: c.kind, name: c.name, label: c.label, status: c.status };
        if (c.parent) data.parent = c.parent;
        els.push({
            group: 'nodes', data, position: pos ? { x: pos.x, y: pos.y } : undefined,
            classes: 'channel ' + c.kind + (opts.labels ? ' labelled' : ''),
        });
    }
    for (const e of scene.edges.values()) {
        const seg = segments(layout.routes.get(e.id), positions.get(e.source), positions.get(e.target));
        els.push({
            group: 'edges',
            data: { ...edgeData(e), ...(seg || {}) },
            classes: edgeClasses(e) + (seg ? ' routed' : ''),
        });
    }
    return els;
}

/** ELK's route as Cytoscape segment weights and distances, relative to the
 *  line between the two ends' centres. `null` for a straight route. */
function segments(route, s, t) {
    if (!route || route.length <= 2 || !s || !t) return null;
    const dx = t.x - s.x;
    const dy = t.y - s.y;
    const len2 = dx * dx + dy * dy;
    if (len2 < 1) return null;
    const len = Math.sqrt(len2);
    const w = [];
    const d = [];
    // A bend on an end's own box (ELK routes from the border) would put the
    // edge's endpoint inside the node, which Cytoscape cannot draw.
    const inside = (p, b) => Math.abs(p.x - b.x) <= b.w / 2 + 1 && Math.abs(p.y - b.y) <= b.h / 2 + 1;
    const bends = route.slice(1, -1).filter(p => !inside(p, s) && !inside(p, t));
    if (bends.length === 0) return null;
    for (const p of bends) {
        const px = p.x - s.x;
        const py = p.y - s.y;
        w.push(((px * dx + py * dy) / len2).toFixed(4));
        d.push(((dx * py - dy * px) / len).toFixed(2));
    }
    return { segW: w.join(' '), segD: d.join(' ') };
}

function edgeData(e) {
    if (e.kind === 'bundle') {
        return {
            id: e.id, source: e.source, target: e.target, kind: 'bundle', count: e.count,
            names: e.names, rate: e.rate, status: e.measured ? (e.status || 'silent') : null,
        };
    }
    return {
        id: e.id, source: e.source, target: e.target, channel: e.channel, kind: e.kind,
        side: e.side, node: e.node, count: e.count,
        status: e.kind === 'topic' ? endpointStatus(e.traffic, e.measured) : null,
        rate: e.traffic?.rate_hz ?? 0,
        traffic: e.traffic,
    };
}

function edgeClasses(e) {
    if (e.kind === 'bundle') return 'bundle' + (e.measured ? ' ' + (e.status || 'silent') : ' unmeasured');
    const status = e.kind === 'topic' ? endpointStatus(e.traffic, e.measured) : '';
    return [e.kind, e.side, status].join(' ');
}

/** A key that changes only when what is drawn changes shape. */
function structureKey(scene) {
    const parts = [];
    for (const g of scene.groups.values()) parts.push(g.id + (g.collapsed ? '+' : '') + '<' + g.parent);
    for (const n of scene.nodes.values()) parts.push(n.id + '<' + n.parent + ':' + n.ports.map(p => p.id).join(','));
    for (const c of scene.channels.values()) parts.push(c.id + '<' + c.parent);
    for (const e of scene.edges.values()) parts.push(e.id);
    return parts.join('\n');
}

/** Everything one hop around an element: a node's ports, their edges, the
 *  channels they reach and those channels' other ends. */
function neighbourhood(cy, ele) {
    let core = ele;
    if (ele.hasClass('ros')) {
        core = ele.union(cy.nodes('.port').filter(p => p.data('node') === ele.id()));
    } else if (ele.isEdge() && ele.data('kind') === 'bundle') {
        return ele.union(ele.connectedNodes()).union(ele.connectedNodes().ancestors());
    } else if (ele.hasClass('port') || ele.isEdge()) {
        const ch = ele.isEdge() ? cy.getElementById(ele.data('channel'))
            : ele.connectedEdges().connectedNodes('.channel');
        core = ch;
    } else if (ele.hasClass('group')) {
        core = ele.union(ele.descendants());
    }
    const edges = core.connectedEdges();
    const channels = edges.connectedNodes('.channel').union(core.filter('.channel'));
    const all = channels.connectedEdges();
    const ends = all.connectedNodes();
    const owners = cy.collection();
    ends.forEach(p => {
        if (p.hasClass('port')) owners.merge(cy.getElementById(p.data('node')));
    });
    return core.union(edges).union(channels).union(all).union(ends).union(owners)
        .union(core.ancestors()).union(owners.ancestors()).union(channels.ancestors());
}

function Tooltip({ text, x, y }) {
    if (!text) return null;
    return html`
        <div class="graph-tooltip" style=${{ left: x + 12 + 'px', top: y + 12 + 'px' }}>
            ${text.split('\n').map((line, i) => html`<div key=${i}>${line}</div>`)}
        </div>
    `;
}

function trafficLines(t) {
    if (!t) return ['not measured'];
    const lines = [formatRate(t.rate_hz) + ', ' + t.messages + ' messages'];
    if (t.since_last_s != null) lines.push('last ' + t.since_last_s.toFixed(1) + ' s ago');
    if (t.latency_p95_ms != null) lines.push('latency p95 ' + t.latency_p95_ms.toFixed(1) + ' ms');
    for (const f of t.flags || []) lines.push(f.kind + ': ' + f.message);
    return lines;
}

function tooltipFor(ele, idx) {
    if (ele.isEdge() && ele.data('kind') === 'bundle') {
        const d = ele.data();
        const names = d.names.slice(0, 12);
        return [d.count + ' topics, ' + formatRate(d.rate),
            ...names, ...(d.names.length > names.length ? ['\u2026'] : [])].join('\n');
    }
    if (ele.isEdge()) {
        const d = ele.data();
        const who = d.node + (d.count > 1 ? ' (+' + (d.count - 1) + ' more)' : '');
        const head = (d.side === 'out' ? 'from ' : 'to ') + who;
        return [ele.data('channel').replace(/^ch:\w+:/, ''), head,
            ...(d.kind === 'topic' ? trafficLines(d.traffic) : [])].join('\n');
    }
    if (ele.hasClass('port')) {
        const verb = { topic: ['subscribes', 'publishes'], service: ['serves', 'calls'], action: ['serves action', 'calls action'] };
        const v = verb[ele.data('kind')][ele.data('side') === 'in' ? 0 : 1];
        const entry = idx[ele.data('kind')].get(ele.data('name'));
        return v + ' ' + ele.data('name') + (entry?.types?.length ? '\n' + entry.types.join(', ') : '');
    }
    if (ele.hasClass('channel')) {
        const entry = idx[ele.data('kind')].get(ele.data('name'));
        const lines = [ele.data('name'), ...(entry?.types || [])];
        if (ele.data('kind') === 'topic') {
            const t = entry?.traffic;
            lines.push(t ? t.status + ', ' + formatRate(t.publish_rate_hz) : 'not measured');
            lines.push((entry?.publishers.length || 0) + ' publishers, ' + (entry?.subscribers.length || 0) + ' subscribers');
        } else if (entry) {
            lines.push(entry.servers.length + ' servers, ' + entry.clients.length + ' clients');
        }
        return lines.join('\n');
    }
    if (ele.hasClass('ros')) {
        const n = idx.nodes.get(ele.data('fqn'));
        const lines = [ele.data('fqn'), 'state: ' + ele.data('state')];
        if (n?.member_id) lines.push('member: ' + n.member_id + (n.matched_by !== 'name' ? ' (matched by ' + n.matched_by + ')' : ''));
        if (n?.duplicate) lines.push('another node has this name');
        return lines.join('\n');
    }
    if (ele.hasClass('group')) {
        return (ele.data('kind') === 'container' ? 'container ' : 'namespace ') + ele.data('name')
            + '\ndouble-click to ' + (ele.hasClass('collapsed') ? 'expand' : 'collapse');
    }
    return null;
}

/** Fit the graph, but zoom a small graph in no further than 1.5. */
function fitCapped(cy) {
    cy.fit(undefined, 30);
    if (cy.zoom() > 1.5) {
        cy.zoom(1.5);
        cy.center();
    }
}

/** Zoom by `factor` about the canvas centre. */
function zoomBy(cy, factor) {
    const level = Math.min(cy.maxZoom(), Math.max(cy.minZoom(), cy.zoom() * factor));
    cy.zoom({ level, renderedPosition: { x: cy.width() / 2, y: cy.height() / 2 } });
}

/** How far a finger moves, in px, to double the zoom in the one-finger
 *  zoom gesture. */
const DRAG_ZOOM_PX = 120;

/** How long after a touch tap a second one makes it a double tap. */
const DOUBLE_TAP_MS = 350;

/**
 * One-finger zoom, as map apps do it: tap, then touch again and drag down to
 * zoom in, up to zoom out, about the point first touched. Cytoscape has
 * pinch only, which needs two hands on a phone held in one.
 *
 * Capture-phase listeners on the container see each touch before Cytoscape
 * does. The second touch's moves are kept from Cytoscape (it would pan);
 * its start and end reach it, so a double tap that does not move stays a
 * double tap. `onSecond` is called when a second touch starts in time,
 * `onZoomed` when it zoomed, so the tap and double tap Cytoscape then
 * reports are ignored.
 */
function installDragZoom(cy, { onSecond, onZoomed }) {
    const el = cy.container();
    let lastTap = null; // { t, x, y } of the last one-finger touch that ended without moving
    let start = null; // { x, y, z, moved, zooming } while a second touch is down
    let first = null; // the first touch's start, to tell a tap from a drag
    const pt = (e) => {
        const r = el.getBoundingClientRect();
        const t = e.touches[0] || e.changedTouches[0];
        return { x: t.clientX - r.left, y: t.clientY - r.top };
    };
    const onStart = (e) => {
        if (e.touches.length !== 1) { start = null; first = null; return; }
        const p = pt(e);
        if (lastTap && Date.now() - lastTap.t < DOUBLE_TAP_MS && Math.hypot(p.x - lastTap.x, p.y - lastTap.y) < 40) {
            start = { x: p.x, y: p.y, z: cy.zoom(), zooming: false };
            lastTap = null;
            onSecond();
        } else {
            first = { x: p.x, y: p.y, t: Date.now() };
        }
    };
    const onMove = (e) => {
        if (!start) {
            if (first && e.touches.length === 1) {
                const p = pt(e);
                if (Math.hypot(p.x - first.x, p.y - first.y) > 10) first = null;
            }
            return;
        }
        if (e.touches.length !== 1) { start = null; return; }
        e.stopPropagation();
        e.preventDefault();
        const p = pt(e);
        const dy = p.y - start.y;
        if (!start.zooming && Math.abs(dy) < 8) return;
        start.zooming = true;
        const level = Math.min(cy.maxZoom(), Math.max(cy.minZoom(), start.z * Math.pow(2, dy / DRAG_ZOOM_PX)));
        cy.zoom({ level, renderedPosition: { x: start.x, y: start.y } });
    };
    const onEnd = (e) => {
        if (start) {
            if (start.zooming) onZoomed();
            start = null;
            return;
        }
        if (first && e.touches.length === 0 && Date.now() - first.t < 300) {
            lastTap = { t: Date.now(), x: first.x, y: first.y };
        }
        first = null;
    };
    const opts = { capture: true, passive: false };
    el.addEventListener('touchstart', onStart, opts);
    el.addEventListener('touchmove', onMove, opts);
    el.addEventListener('touchend', onEnd, opts);
    el.addEventListener('touchcancel', onEnd, opts);
    return () => {
        el.removeEventListener('touchstart', onStart, opts);
        el.removeEventListener('touchmove', onMove, opts);
        el.removeEventListener('touchend', onEnd, opts);
        el.removeEventListener('touchcancel', onEnd, opts);
    };
}

function selectionOf(ele) {
    if (ele.hasClass('ros')) {
        return { type: 'node', id: ele.data('fqn'), data: { fqn: ele.data('fqn'), memberId: ele.data('memberId') } };
    }
    if (ele.hasClass('group')) {
        return { type: 'group', id: ele.id(), data: { kind: ele.data('kind'), name: ele.data('name') } };
    }
    if (ele.isEdge() && ele.data('kind') === 'bundle') {
        return {
            type: 'bundle', id: ele.id(),
            data: { source: ele.data('source'), target: ele.data('target'), names: ele.data('names') },
        };
    }
    let ch = ele;
    if (ele.isEdge()) ch = ele.cy().getElementById(ele.data('channel'));
    else if (ele.hasClass('port')) {
        return { type: ele.data('kind'), id: ele.data('name'), data: { kind: ele.data('kind'), name: ele.data('name') } };
    }
    return { type: ch.data('kind'), id: ch.data('name'), data: { kind: ch.data('kind'), name: ch.data('name') } };
}

export function GraphView() {
    const containerRef = useRef(null);
    const cyRef = useRef(null);
    // The instance as state too, so the effects that need it run once it exists.
    const [cyInst, setCyInst] = useState(null);
    const keyRef = useRef(null);
    const layoutSeq = useRef(0);
    const firstLayout = useRef(true);
    const [opts, setOpts] = useState(loadOpts);
    // null until the first snapshot; a store signal so Back restores it.
    const collapsed = graphCollapsed.value;
    const setCollapsed = useCallback((v) => {
        graphCollapsed.value = typeof v === 'function' ? v(graphCollapsed.peek()) : v;
    }, []);
    const [tooltip, setTooltip] = useState(null);
    const [search, setSearch] = useState('');
    const [laying, setLaying] = useState(false);
    const snap = graphSnapshot.value;
    const nodesMap = nodes.value;
    const view = currentView.value;
    const pendingJump = useRef(null);
    const centreRef = useRef(null);
    // What the next layout keeps still: a box's top-left corner where it
    // was on screen (one box expanded or collapsed), or the whole graph
    // fitted (Expand all, Collapse all).
    const anchorRef = useRef(null);
    const fitNextRef = useRef(false);
    const suppressTapUntil = useRef(0);
    const [showOpts, setShowOpts] = useState(false);
    // A touch tap opens the panel only once the double-tap window has
    // passed: on a phone the panel is a bottom sheet over the lower part of
    // the screen, and opened at once it would take the second touch of a
    // double tap (or of the one-finger zoom) meant for the graph.
    const pendingOpen = useRef(null);
    const cancelPendingOpen = (restore) => {
        const p = pendingOpen.current;
        if (!p) return;
        clearTimeout(p.timer);
        pendingOpen.current = null;
        if (restore) graphSelectedElement.value = p.prev;
    };

    const idx = useMemo(() => indexSnapshot(snap), [snap]);

    // First view of a large graph: top-level namespaces collapsed.
    useEffect(() => {
        if (collapsed !== null || !snap) return;
        const visible = (snap.nodes || []).filter(n => n.role !== 'own');
        const initial = new Set();
        if (visible.length > COLLAPSE_ABOVE) {
            for (const n of visible) {
                const levels = namespaceLevels(getNamespace(n.fqn));
                if (levels.length > 1) initial.add(nsGroupId(levels[1]));
            }
        }
        setCollapsed(initial);
    }, [snap, collapsed]);

    useEffect(() => { localStorage.setItem(OPTS_KEY, JSON.stringify(opts)); }, [opts]);

    const scene = useMemo(
        () => (snap && collapsed ? buildScene(snap, opts, collapsed) : null),
        [snap, opts, collapsed],
    );

    // Create Cytoscape once the canvas exists (it is rendered once a snapshot is).
    const hasSnap = !!snap;
    useEffect(() => {
        if (view !== 'graph' || !hasSnap || !containerRef.current || cyRef.current) return;
        const cy = cytoscape({
            container: containerRef.current,
            elements: [],
            style: getCyStyle(isDarkTheme()),
            layout: { name: 'preset' },
            minZoom: 0.05,
            maxZoom: 4,
            wheelSensitivity: 0.3,
            autoungrabify: true,
            boxSelectionEnabled: false,
        });
        cyRef.current = cy;
        keyRef.current = null;
        firstLayout.current = true;
        setCyInst(cy);
        // The panel opening or closing resizes the canvas. Cytoscape keeps
        // the pan, so the graph stays where it is on screen; only an
        // element just jumped to (search, a row in the panel) is kept
        // centred through it.
        const ro = new ResizeObserver(() => {
            cy.resize();
            const f = centreRef.current;
            if (f && Date.now() - f.at < 1500) {
                const ele = cy.getElementById(f.id);
                if (ele.length) cy.center(ele);
            }
        });
        ro.observe(containerRef.current);
        const removeDragZoom = installDragZoom(cy, {
            // A second touch: the first was not a tap to inspect.
            onSecond: () => cancelPendingOpen(false),
            // It zoomed: neither touch selects anything.
            onZoomed: () => {
                cancelPendingOpen(true);
                suppressTapUntil.current = Date.now() + 400;
            },
        });
        return () => {
            removeDragZoom();
            ro.disconnect();
            cy.destroy();
            cyRef.current = null;
            setCyInst(null);
        };
    }, [view, hasSnap]);

    // Interaction handlers; they read the latest index through a ref.
    const idxRef = useRef(idx);
    idxRef.current = idx;
    useEffect(() => {
        const cy = cyRef.current;
        if (!cy) return;
        const suppressed = () => Date.now() < suppressTapUntil.current;
        const onTap = (evt) => {
            if (suppressed()) return;
            const ele = evt.target;
            if (ele === cy) {
                graphSelectedElement.value = null;
                cy.elements().removeClass('faded');
                return;
            }
            const touch = (evt.originalEvent?.type || '').startsWith('touch');
            if (touch && !graphPanelOpen.peek()) {
                cancelPendingOpen(false);
                const prev = graphSelectedElement.peek();
                graphSelectedElement.value = selectionOf(ele);
                pendingOpen.current = {
                    prev,
                    timer: setTimeout(() => {
                        pendingOpen.current = null;
                        graphPanelOpen.value = true;
                    }, DOUBLE_TAP_MS),
                };
                return;
            }
            graphSelectedElement.value = selectionOf(ele);
            graphPanelOpen.value = true;
        };
        const onDblTap = (evt) => {
            if (suppressed()) return;
            cancelPendingOpen(false);
            const ele = evt.target;
            if (ele !== cy && ele.hasClass && ele.hasClass('group')) toggleGroup(ele.id());
        };
        const onOver = (evt) => {
            const text = tooltipFor(evt.target, idxRef.current);
            if (!text) return;
            const p = evt.renderedPosition || evt.target.renderedPosition?.() || { x: 0, y: 0 };
            setTooltip({ text, x: p.x, y: p.y });
        };
        const onOut = () => setTooltip(null);
        cy.on('tap', onTap);
        cy.on('dbltap', onDblTap);
        cy.on('mouseover', 'node, edge', onOver);
        cy.on('mouseout', 'node, edge', onOut);
        cy.on('viewport', onOut);
        return () => {
            cy.off('tap', onTap);
            cy.off('dbltap', onDblTap);
            cy.off('mouseover', 'node, edge', onOver);
            cy.off('mouseout', 'node, edge', onOut);
            cy.off('viewport', onOut);
        };
    }, [cyInst]);

    // Draw: lay out on a change of shape, update data otherwise.
    useEffect(() => {
        const cy = cyRef.current;
        if (!cy || !scene) return;
        const key = structureKey(scene);
        if (key === keyRef.current) {
            cy.batch(() => {
                for (const e of scene.edges.values()) {
                    const ce = cy.getElementById(e.id);
                    if (ce.length) {
                        const routed = ce.hasClass('routed');
                        ce.data(edgeData(e));
                        ce.classes(edgeClasses(e) + (routed ? ' routed' : ''));
                    }
                }
                for (const c of scene.channels.values()) {
                    cy.getElementById(c.id).data('status', c.status);
                }
            });
            return;
        }
        const seq = ++layoutSeq.current;
        setLaying(true);
        layoutScene(scene).then((layout) => {
            if (seq !== layoutSeq.current || cyRef.current !== cy) return;
            const els = toElements(scene, layout, nodes.value, opts);
            cy.batch(() => {
                cy.elements().remove();
                cy.add(els);
            });
            keyRef.current = key;
            const anchor = anchorRef.current;
            anchorRef.current = null;
            if (firstLayout.current || fitNextRef.current) {
                fitCapped(cy);
                firstLayout.current = false;
                fitNextRef.current = false;
            } else if (anchor) {
                const ele = cy.getElementById(anchor.id);
                if (ele.length) {
                    const b = ele.renderedBoundingBox({ includeLabels: false });
                    cy.panBy({ x: anchor.x - b.x1, y: anchor.y - b.y1 });
                }
            }
            applySelection(cy);
            if (pendingJump.current) {
                const target = pendingJump.current;
                pendingJump.current = null;
                focusOn(cy, target);
            }
            setLaying(false);
        }).catch((e) => {
            console.error('[graph] layout failed:', e);
            setLaying(false);
        });
    }, [scene, cyInst]);

    // Member states change between snapshots (SSE): restyle in place.
    useEffect(() => {
        const cy = cyInst;
        if (!cy) return;
        cy.batch(() => {
            cy.nodes('.ros').forEach((ele) => {
                const state = stateOf({ role: ele.data('role'), memberId: ele.data('memberId') }, nodesMap);
                if (state !== ele.data('state')) {
                    ele.removeClass('state-' + ele.data('state'));
                    ele.data('state', state);
                    ele.addClass('state-' + state);
                }
            });
        });
    }, [nodesMap, cyInst]);

    // Theme.
    useEffect(() => {
        const cy = cyRef.current;
        if (cy) cy.style(getCyStyle(isDarkTheme()));
    }, [theme.value]);

    // Selection: highlight its neighbourhood.
    const selected = graphSelectedElement.value;
    useEffect(() => { if (cyRef.current) applySelection(cyRef.current); }, [selected]);

    function applySelection(cy) {
        const sel = graphSelectedElement.peek();
        cy.elements().removeClass('faded').unselect();
        if (!sel) return;
        const ele = elementForSelection(cy, sel);
        if (!ele || ele.empty()) return;
        ele.select();
        const keep = neighbourhood(cy, ele);
        cy.elements().not(keep).addClass('faded');
    }

    function elementForSelection(cy, sel) {
        if (sel.type === 'node') {
            const n = cy.getElementById(nodeId(sel.id));
            if (n.length) return n;
            // A container is its box.
            return cy.getElementById(containerGroupId(sel.id));
        }
        if (sel.type === 'group' || sel.type === 'bundle') return cy.getElementById(sel.id);
        return cy.getElementById(channelId(sel.type, sel.id));
    }

    function focusOn(cy, sel) {
        graphSelectedElement.value = sel;
        graphPanelOpen.value = true;
        // After the panel has opened and narrowed the canvas.
        setTimeout(() => {
            if (cy.destroyed()) return;
            cy.resize();
            const ele = elementForSelection(cy, sel);
            if (ele && ele.length) {
                cy.zoom(Math.max(cy.zoom(), 1));
                cy.center(ele);
                centreRef.current = { id: ele.id(), at: Date.now() };
            }
        }, 60);
    }

    /** Keep box `gid` where it is on screen through the next layout. */
    const anchorOn = (gid) => {
        const ele = cyRef.current?.getElementById(gid);
        if (!ele || !ele.length) return;
        const b = ele.renderedBoundingBox({ includeLabels: false });
        anchorRef.current = { id: gid, x: b.x1, y: b.y1 };
    };

    const toggleGroup = useCallback((gid) => {
        anchorOn(gid);
        setCollapsed((prev) => {
            const next = new Set(prev || []);
            if (next.has(gid)) next.delete(gid); else next.add(gid);
            return next;
        });
    }, []);

    /** Expand everything that hides `fqn`, then select it. */
    const jumpToNode = useCallback((fqn) => {
        const node = idxRef.current.nodes.get(fqn);
        if (!node) return;
        const hiding = new Set(namespaceLevels(getNamespace(fqn)).map(nsGroupId));
        if (node.container) {
            hiding.add(containerGroupId(node.container));
            for (const l of namespaceLevels(getNamespace(node.container))) hiding.add(nsGroupId(l));
        }
        const sel = { type: 'node', id: fqn, data: { fqn, memberId: node.member_id } };
        const cy = cyRef.current;
        if (collapsed && [...hiding].some(g => collapsed.has(g))) {
            pendingJump.current = sel;
            setCollapsed(new Set([...collapsed].filter(g => !hiding.has(g))));
        } else if (cy) {
            focusOn(cy, sel);
        }
    }, [collapsed]);

    // Events from the panel.
    useEffect(() => {
        const onJump = (e) => jumpToNode(e.detail);
        const onGroup = (e) => {
            const { groupId, action } = e.detail || {};
            if (!groupId) return;
            anchorOn(groupId);
            setCollapsed((prev) => {
                const next = new Set(prev || []);
                if (action === 'collapse') next.add(groupId);
                else if (action === 'expand') next.delete(groupId);
                else if (action === 'expand-all') {
                    // The group and every group under its path.
                    const path = groupId.replace(/^g:(ns|c):/, '');
                    for (const g of [...next]) {
                        const p = g.replace(/^g:(ns|c):/, '');
                        if (path === '/' || p === path || p.startsWith(path + '/')) next.delete(g);
                    }
                }
                return next;
            });
        };
        document.addEventListener('graph-jump', onJump);
        document.addEventListener('graph-group', onGroup);
        return () => {
            document.removeEventListener('graph-jump', onJump);
            document.removeEventListener('graph-group', onGroup);
        };
    }, [jumpToNode]);

    const setOpt = (k) => (e) => setOpts({ ...opts, [k]: e.target.checked });

    const collapseAll = () => {
        if (!snap) return;
        const all = new Set();
        for (const n of snap.nodes || []) {
            const levels = namespaceLevels(getNamespace(n.fqn));
            if (levels.length > 1) all.add(nsGroupId(levels[1]));
        }
        fitNextRef.current = true;
        setCollapsed(all);
    };

    const expandAll = () => {
        fitNextRef.current = true;
        setCollapsed(new Set());
    };

    const onSearch = (e) => {
        e.preventDefault();
        const q = search.trim();
        if (!q || !snap) return;
        const exact = idx.nodes.get(q);
        const hit = exact || (snap.nodes || []).find(n => n.fqn.includes(q));
        if (hit) jumpToNode(hit.fqn);
    };

    if (!snap) {
        return html`
            <div class="graph-view">
                <div class="graph-message">
                    <div class="graph-message-text">Waiting for graph data...</div>
                    <div class="graph-message-sub">Graph will appear once nodes are running.</div>
                </div>
            </div>
        `;
    }

    const counts = scene
        ? `${(snap.nodes || []).length} nodes, ${(snap.topics || []).length} topics`
            + (snap.traffic ? '' : ' · traffic not measured (interception off)')
        : '';

    return html`
        <div class="graph-view">
            <div class="graph-toolbar">
                <form class="graph-search" onSubmit=${onSearch}>
                    <input type="search" placeholder="Find node..." value=${search}
                        onInput=${(e) => setSearch(e.target.value)} list="graph-node-names" />
                    <datalist id="graph-node-names">
                        ${(snap.nodes || []).map(n => html`<option key=${n.fqn} value=${n.fqn} />`)}
                    </datalist>
                </form>
                <div class="graph-controls">
                    <span class="graph-stats">${laying ? 'laying out… ' : ''}${counts}</span>
                    <button class="graph-btn graph-opts-toggle ${showOpts ? 'active' : ''}"
                        onClick=${() => setShowOpts(!showOpts)} aria-expanded=${showOpts}>Filters ▾</button>
                    <div class="graph-options ${showOpts ? 'open' : ''}">
                    <label class="graph-infra-toggle" title="rosout, parameter events, tf, clock, diagnostics, parameter services">
                        <input type="checkbox" checked=${opts.infra} onChange=${setOpt('infra')} /><span>Infra</span>
                    </label>
                    <label class="graph-infra-toggle" title="Names with a segment starting with _ (ros2 --include-hidden)">
                        <input type="checkbox" checked=${opts.hidden} onChange=${setOpt('hidden')} /><span>Hidden</span>
                    </label>
                    <label class="graph-infra-toggle">
                        <input type="checkbox" checked=${opts.services} onChange=${setOpt('services')} /><span>Services</span>
                    </label>
                    <label class="graph-infra-toggle">
                        <input type="checkbox" checked=${opts.actions} onChange=${setOpt('actions')} /><span>Actions</span>
                    </label>
                    <label class="graph-infra-toggle" title="Topics and services with nobody on the receiving side (mostly debug output)">
                        <input type="checkbox" checked=${opts.unused} onChange=${setOpt('unused')} /><span>Unused outputs</span>
                    </label>
                    <label class="graph-infra-toggle">
                        <input type="checkbox" checked=${opts.labels} onChange=${setOpt('labels')} /><span>Labels</span>
                    </label>
                    </div>
                    <button class="graph-btn" onClick=${expandAll} title="Expand every group">Expand all</button>
                    <button class="graph-btn" onClick=${collapseAll} title="Collapse top-level namespaces">Collapse all</button>
                </div>
            </div>
            <div class="graph-canvas-wrapper">
                <div class="graph-canvas" ref=${containerRef}></div>
                <div class="graph-zoom">
                    <button class="graph-zoom-btn" aria-label="Zoom in" title="Zoom in"
                        onClick=${() => cyRef.current && zoomBy(cyRef.current, 1.5)}>+</button>
                    <button class="graph-zoom-btn" aria-label="Zoom out" title="Zoom out"
                        onClick=${() => cyRef.current && zoomBy(cyRef.current, 1 / 1.5)}>−</button>
                    <button class="graph-zoom-btn fit" aria-label="Fit to screen" title="Fit to screen"
                        onClick=${() => cyRef.current && fitCapped(cyRef.current)}>Fit</button>
                </div>
                ${tooltip && html`<${Tooltip} ...${tooltip} />`}
                <${Legend} traffic=${snap.traffic} />
            </div>
        </div>
    `;
}

function Legend({ traffic }) {
    return html`
        <div class="graph-legend">
            <span><i class="lg-node running"></i>running</span>
            <span><i class="lg-node loading"></i>starting</span>
            <span><i class="lg-node failed"></i>failed</span>
            <span><i class="lg-node stopped"></i>stopped</span>
            <span><i class="lg-node foreign"></i>not ours</span>
            ${traffic ? html`
                <span><i class="lg-edge flowing"></i>flowing</span>
                <span><i class="lg-edge silent"></i>silent</span>
                <span><i class="lg-edge warning"></i>warning</span>
                <span><i class="lg-edge incompatible"></i>QoS mismatch</span>
            ` : html`<span><i class="lg-edge unmeasured"></i>not measured</span>`}
        </div>
    `;
}
