// graph-layout.js — lay out a scene (graph-model.js) with ELK (phase 108).
//
// ELK's layered algorithm takes the scene as it is: groups are compound
// nodes, a ROS node's endpoints are ports with a fixed side (inputs WEST,
// outputs EAST), and topics, services and actions are small nodes of their
// own. The result is a position per drawn element in absolute coordinates;
// the view applies them and does no layout of its own.

import ELK from '../vendor/elk.bundled.esm.js';

/** ELK in a Web Worker (`elk-worker.js`), so laying out a large graph does
 *  not freeze the page (phase 105 W6); on the main thread where a module
 *  worker cannot start. */
function makeElk() {
    if (typeof Worker === 'function') {
        try {
            const url = new URL('../elk-worker.js', import.meta.url);
            return new ELK({ workerFactory: () => new Worker(url, { type: 'module' }) });
        } catch (e) {
            console.warn('[graph] layout worker unavailable, laying out on the page:', e);
        }
    }
    return new ELK();
}
const elk = makeElk();

/** Sizes, shared with graph-styles.js so the drawing matches the layout. */
export const SIZES = {
    port: 6,
    portPitch: 11,
    channel: 12,
    charWidth: 7,
    nodeMinWidth: 56,
    nodeHeight: 28,
    collapsedHeight: 34,
};

/** A node box's size: wide enough for its label, tall enough for its ports. */
export function nodeSize(node) {
    const ins = node.ports.filter(p => p.side === 'in').length;
    const outs = node.ports.filter(p => p.side === 'out').length;
    const w = Math.max(node.label.length * SIZES.charWidth + 20, SIZES.nodeMinWidth);
    const h = Math.max(SIZES.nodeHeight, Math.max(ins, outs) * SIZES.portPitch + 10);
    return { w, h };
}

/** A collapsed group's box. */
export function collapsedSize(group) {
    const text = group.label + ' (' + group.members + ')';
    return { w: Math.max(text.length * SIZES.charWidth + 28, 70), h: SIZES.collapsedHeight };
}

export function buildElkGraph(scene) {
    const root = {
        id: 'root',
        layoutOptions: {
            'elk.algorithm': 'layered',
            'elk.direction': 'RIGHT',
            'elk.hierarchyHandling': 'INCLUDE_CHILDREN',
            'elk.layered.crossingMinimization.strategy': 'LAYER_SWEEP',
            'elk.layered.nodePlacement.strategy': 'NETWORK_SIMPLEX',
            'elk.layered.spacing.nodeNodeBetweenLayers': '40',
            'elk.spacing.nodeNode': '22',
            'elk.spacing.edgeNode': '12',
            'elk.spacing.edgeEdge': '6',
            'elk.spacing.componentComponent': '40',
            'elk.padding': '[top=20,left=20,bottom=20,right=20]',
            // Edge routes relative to the root, wherever ELK files the edge.
            'elk.json.edgeCoords': 'ROOT',
        },
        children: [],
        edges: [],
    };
    const byId = new Map([['root', root]]);
    const place = (elkNode, parent) => {
        byId.set(elkNode.id, elkNode);
        return { elkNode, parent: parent || 'root' };
    };
    const pending = [];

    for (const g of scene.groups.values()) {
        if (g.collapsed) {
            const { w, h } = collapsedSize(g);
            pending.push(place({ id: g.id, width: w, height: h }, g.parent));
        } else {
            pending.push(place({
                id: g.id,
                children: [],
                layoutOptions: {
                    'elk.padding': g.kind === 'container'
                        ? '[top=26,left=12,bottom=12,right=12]'
                        : '[top=28,left=14,bottom=14,right=14]',
                },
            }, g.parent));
        }
    }
    for (const n of scene.nodes.values()) {
        const { w, h } = nodeSize(n);
        const ins = n.ports.filter(p => p.side === 'in');
        const outs = n.ports.filter(p => p.side === 'out');
        const portsOf = (list, side) => list.map((p, i) => ({
            id: p.id,
            width: SIZES.port,
            height: SIZES.port,
            layoutOptions: {
                'elk.port.side': side,
                'elk.port.index': String(side === 'WEST' ? list.length - 1 - i : i),
            },
        }));
        pending.push(place({
            id: n.id,
            width: w,
            height: h,
            ports: [...portsOf(ins, 'WEST'), ...portsOf(outs, 'EAST')],
            layoutOptions: { 'elk.portConstraints': 'FIXED_ORDER' },
        }, n.parent));
    }
    for (const c of scene.channels.values()) {
        pending.push(place({ id: c.id, width: SIZES.channel, height: SIZES.channel }, c.parent));
    }
    for (const { elkNode, parent } of pending) {
        const p = byId.get(parent) || root;
        (p.children || root.children).push(elkNode);
    }
    for (const e of scene.edges.values()) {
        root.edges.push({ id: e.id, sources: [e.source], targets: [e.target] });
    }
    return root;
}

/**
 * Lay the scene out. Resolves to `{ pos, routes }` in absolute coordinates:
 * `pos` maps groups, nodes, ports and channels to `{x, y, w, h}` with x/y
 * the CENTRE (Cytoscape's convention); `routes` maps an edge id to the
 * points ELK routed it through, start and end included.
 */
export async function layoutScene(scene) {
    const result = await elk.layout(buildElkGraph(scene));
    const pos = new Map();
    const routes = new Map();
    const walk = (n, ox, oy) => {
        const x = ox + (n.x || 0);
        const y = oy + (n.y || 0);
        if (n.id !== 'root') {
            pos.set(n.id, { x: x + n.width / 2, y: y + n.height / 2, w: n.width, h: n.height });
        }
        for (const p of n.ports || []) {
            pos.set(p.id, {
                x: x + p.x + p.width / 2, y: y + p.y + p.height / 2, w: p.width, h: p.height,
            });
        }
        // Routes are relative to the root (`elk.json.edgeCoords`).
        for (const e of n.edges || []) {
            const s = (e.sections || [])[0];
            if (!s) continue;
            routes.set(e.id, [s.startPoint, ...(s.bendPoints || []), s.endPoint]);
        }
        for (const c of n.children || []) walk(c, x, y);
    };
    walk(result, 0, 0);
    return { pos, routes };
}
