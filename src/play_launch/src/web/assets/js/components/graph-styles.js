// graph-styles.js — the Cytoscape stylesheet for the graph view (phase 108).
//
// Node fill is the member's state, edge colour the endpoint's traffic,
// edge width the rate. Sizes come from graph-layout.js's SIZES, so what is
// drawn is what ELK laid out.

import { SIZES } from './graph-layout.js';

/** A theme token's current value (theme.css), or `fallback` when unset. */
function token(name, fallback) {
    const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
    return v || fallback;
}

/** Colours for a member's state; shared with the panel's legend. */
export function stateColor(state, isDark) {
    switch (state) {
        case 'running': case 'loaded':
            return isDark ? '#22c55e' : '#16a34a';
        case 'loading': case 'pending': case 'starting':
            return isDark ? '#fbbf24' : '#d97706';
        case 'failed':
            return isDark ? '#ef4444' : '#dc2626';
        case 'stopped': case 'unloaded': case 'blocked':
            return isDark ? '#9ca3af' : '#6b7280';
        default:
            return isDark ? '#6b7280' : '#9ca3af';
    }
}

/** Colours for traffic on an edge or a topic. */
export function trafficColor(status, isDark) {
    switch (status) {
        case 'flowing': return isDark ? '#60a5fa' : '#2563eb';
        case 'silent': return isDark ? '#6b7280' : '#9ca3af';
        case 'warning': return isDark ? '#fbbf24' : '#d97706';
        case 'incompatible': return isDark ? '#f87171' : '#dc2626';
        default: return isDark ? '#6b7280' : '#9ca3af';
    }
}

/** Edge width from a rate: 1 px silent, ~4 px at 100 Hz, capped at 6. */
export function rateWidth(hz) {
    if (!hz || hz <= 0) return 1.2;
    return Math.min(6, 1.5 + Math.log10(1 + hz) * 1.3);
}

export function getCyStyle(isDark) {
    const bg = token('--bg-primary', isDark ? '#1a1d23' : '#ffffff');
    const text = token('--text-primary', isDark ? '#e5e7eb' : '#1f2937');
    const textMuted = token('--text-secondary', isDark ? '#8a8d91' : '#6c757d');
    const nsBorder = isDark ? '#556677' : '#a0b4c8';
    const containerBorder = isDark ? '#a78bfa' : '#7c3aed';
    const nodeFill = isDark ? '#2a2f3a' : '#ffffff';
    const serviceColor = isDark ? '#c084fc' : '#9333ea';
    const actionColor = isDark ? '#f472b6' : '#db2777';

    const nsShade = (ele) => {
        const depth = ele.data('depth') || 0;
        if (isDark) {
            const v = Math.min(30 + depth * 8, 62);
            return `rgb(${v},${v + 2},${v + 5})`;
        }
        const v = Math.max(246 - depth * 8, 206);
        return `rgb(${v},${v - 1},${v - 3})`;
    };

    return [
        {
            selector: 'node.group',
            style: {
                'shape': 'round-rectangle',
                'background-color': nsShade,
                'background-opacity': 1,
                'border-color': nsBorder,
                'border-width': 1.5,
                'label': 'data(title)',
                'text-valign': 'top',
                'text-halign': 'center',
                'text-margin-y': -3,
                'font-size': '12px',
                'font-weight': 'bold',
                'color': textMuted,
                'padding': '12px',
                'min-zoomed-font-size': 6,
                'events': 'yes',
            },
        },
        {
            selector: 'node.group.container',
            style: {
                'border-color': containerBorder,
                'border-width': 2,
                'border-style': 'solid',
                'background-color': isDark ? '#251f36' : '#f6f2ff',
            },
        },
        {
            selector: 'node.group.collapsed',
            style: {
                // A leaf: ELK sized it, so no compound padding on top.
                'padding': '0px',
                'text-valign': 'center',
                'text-margin-y': 0,
                'width': 'data(w)',
                'height': 'data(h)',
                'border-style': 'double',
                'border-width': 3,
            },
        },
        {
            selector: 'node.ros',
            style: {
                'shape': 'round-rectangle',
                'width': 'data(w)',
                'height': 'data(h)',
                'background-color': nodeFill,
                'border-width': 2.5,
                'border-color': (ele) => stateColor(ele.data('state'), isDark),
                'label': 'data(label)',
                'text-valign': 'center',
                'text-halign': 'center',
                'font-size': '11px',
                'color': text,
                'min-zoomed-font-size': 5,
            },
        },
        {
            selector: 'node.ros.foreign',
            style: { 'border-style': 'dashed', 'border-color': textMuted },
        },
        {
            selector: 'node.ros.own',
            style: { 'border-style': 'dotted', 'border-color': textMuted },
        },
        {
            selector: 'node.ros.state-failed',
            style: { 'background-color': isDark ? '#3b1d1d' : '#fef2f2' },
        },
        {
            selector: 'node.port',
            style: {
                'shape': 'rectangle',
                'width': SIZES.port,
                'height': SIZES.port,
                'background-color': textMuted,
                'border-width': 0,
                'label': '',
                'z-compound-depth': 'top',
                'events': 'yes',
            },
        },
        { selector: 'node.port.service', style: { 'background-color': serviceColor, 'shape': 'diamond' } },
        { selector: 'node.port.action', style: { 'background-color': actionColor, 'shape': 'diamond' } },
        {
            selector: 'node.channel',
            style: {
                'shape': 'ellipse',
                'width': SIZES.channel,
                'height': SIZES.channel,
                'background-color': (ele) => trafficColor(ele.data('status'), isDark),
                'border-width': 1,
                'border-color': bg,
                'label': '',
                'z-compound-depth': 'top',
            },
        },
        {
            selector: 'node.channel.labelled',
            style: {
                'label': 'data(label)',
                'font-size': '9px',
                'color': textMuted,
                'text-valign': 'bottom',
                'text-margin-y': 2,
                'min-zoomed-font-size': 8,
            },
        },
        { selector: 'node.channel.service', style: { 'shape': 'diamond', 'background-color': serviceColor } },
        { selector: 'node.channel.action', style: { 'shape': 'star', 'background-color': actionColor } },
        {
            selector: 'edge',
            style: {
                'curve-style': 'straight',
                'width': (ele) => rateWidth(ele.data('rate')),
                'line-color': (ele) => trafficColor(ele.data('status'), isDark),
                'target-arrow-shape': 'none',
                'opacity': 0.85,
                'z-compound-depth': 'top',
            },
        },
        {
            // The route ELK chose, through its bend points.
            selector: 'edge.routed',
            style: {
                'curve-style': 'segments',
                'segment-weights': (ele) => ele.data('segW'),
                'segment-distances': (ele) => ele.data('segD'),
                'edge-distances': 'node-position',
            },
        },
        {
            // Topics between two collapsed boxes, drawn as one edge.
            selector: 'edge.bundle',
            style: {
                'width': (ele) => Math.min(8, 1.5 + Math.log2(1 + ele.data('count'))),
                'target-arrow-shape': 'triangle',
                'target-arrow-color': (ele) => trafficColor(ele.data('status'), isDark),
                'arrow-scale': 0.8,
                'opacity': 0.7,
            },
        },
        { selector: 'edge.unmeasured', style: { 'line-style': 'dashed', 'line-dash-pattern': [5, 3] } },
        { selector: 'edge.service', style: { 'line-color': serviceColor, 'line-style': 'dotted', 'width': 1.5 } },
        { selector: 'edge.action', style: { 'line-color': actionColor, 'line-style': 'dotted', 'width': 1.5 } },
        {
            selector: 'edge.in',
            style: {
                'target-arrow-shape': 'triangle',
                'target-arrow-color': (ele) => trafficColor(ele.data('status'), isDark),
                'arrow-scale': 0.6,
            },
        },
        { selector: '.faded', style: { 'opacity': 0.12 } },
        {
            selector: 'node:selected',
            style: { 'overlay-color': isDark ? '#93c5fd' : '#3b82f6', 'overlay-opacity': 0.25, 'overlay-padding': 4 },
        },
        {
            selector: 'node.group:selected',
            style: { 'overlay-opacity': 0, 'border-color': isDark ? '#93c5fd' : '#3b82f6', 'border-width': 3 },
        },
        {
            selector: 'edge:selected',
            style: { 'overlay-color': isDark ? '#93c5fd' : '#3b82f6', 'overlay-opacity': 0.3 },
        },
    ];
}
