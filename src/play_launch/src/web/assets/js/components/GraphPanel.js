// GraphPanel — the graph view's right panel (phase 108).
//
// What is selected decides the view:
// - a node: its endpoints (and, for a member, parameters and logs)
// - a group: the namespace's or container's nodes with their states
// - a topic, service or action: its endpoints on both sides, with QoS and
//   the traffic measured on each

import { useState, useMemo } from '../vendor/hooks.module.js';
import { html } from '../html.js';
import {
    graphSelectedElement, graphPanelOpen, nodes, graphSnapshot, getStatusString,
    graphCollapsed,
} from '../store.js';
import { TopicsTab, EndpointSections, PeerRow } from './TopicsTab.js';
import { ParametersTab } from './ParametersTab.js';
import { LogTab } from './LogTab.js';
import { useEscape } from '../hooks.js';
import { clickable } from '../a11y.js';
import { indexSnapshot, getNamespace, formatRate } from './graph-model.js';

function close() {
    graphSelectedElement.value = null;
    graphPanelOpen.value = false;
}

function Header({ title, subtitle, badge }) {
    return html`
        <div class="right-panel-header">
            <span class="right-panel-title">
                <span title=${subtitle || title}>${title}</span>
                ${badge && html`<span class="state-badge ${badge}">${badge}</span>`}
            </span>
            <button class="panel-close-btn" onClick=${close}>×</button>
        </div>
    `;
}

function groupAction(groupId, action) {
    document.dispatchEvent(new CustomEvent('graph-group', { detail: { groupId, action } }));
}

// ─── Node ──────────────────────────────────────────────────────────────────

function NodeDetail({ data }) {
    const [tab, setTab] = useState('topics');
    const snap = graphSnapshot.value;
    const node = useMemo(() => (snap?.nodes || []).find(n => n.fqn === data.fqn), [snap, data.fqn]);
    const memberId = node?.member_id || data.memberId;

    if (!memberId) {
        const what = node?.role === 'own' ? 'play_launch’s own node' : 'Not started by this run';
        return html`
            <${Header} title=${data.fqn} />
            <div class="graph-panel-message">${what}${node?.duplicate ? ' · another node has this name' : ''}</div>
            <div class="right-panel-content">
                <div class="tab-content" style=${{ display: 'flex' }}>
                    <${EndpointSections} fqns=${[data.fqn]} />
                </div>
            </div>
        `;
    }

    const storeNode = nodes.value.get(memberId);
    const statusStr = getStatusString(storeNode?.status);
    const isComposable = storeNode?.node_type === 'composable_node';
    const containerName = (isComposable && !storeNode?.has_own_logs) ? storeNode?.container_name : null;
    const how = node && node.matched_by !== 'name'
        ? html`<div class="graph-panel-note">Matched to ${memberId} by ${node.matched_by}: the launch file does not name this node.</div>`
        : null;

    return html`
        <${Header} title=${data.fqn} subtitle=${memberId} badge=${statusStr} />
        ${how}
        <div class="right-panel-tabs">
            ${['topics', 'params', 'stdout', 'stderr'].map(t => html`
                <button key=${t} class="tab-btn ${tab === t ? 'active' : ''}" onClick=${() => setTab(t)}>
                    ${t === 'topics' ? 'Endpoints' : t === 'params' ? 'Params' : t}
                </button>
            `)}
        </div>
        <div class="right-panel-content">
            <div class="tab-content" style=${{ display: 'flex' }}>
                ${tab === 'topics' && html`<${TopicsTab} nodeName=${memberId} />`}
                ${tab === 'params' && html`<${ParametersTab} nodeName=${memberId} />`}
                ${tab === 'stdout' && html`<${LogTab} nodeName=${memberId} logType="stdout" containerName=${containerName} />`}
                ${tab === 'stderr' && html`<${LogTab} nodeName=${memberId} logType="stderr" containerName=${containerName} />`}
            </div>
        </div>
    `;
}

// ─── Group ─────────────────────────────────────────────────────────────────

function GroupDetail({ id, data }) {
    const snap = graphSnapshot.value;
    const idx = useMemo(() => indexSnapshot(snap), [snap]);
    const members = useMemo(() => {
        const all = snap?.nodes || [];
        if (data.kind === 'container') {
            return all.filter(n => n.fqn === data.name || n.container === data.name);
        }
        const ns = data.name;
        return all.filter(n => {
            const nns = getNamespace(n.fqn);
            return ns === '/' || nns === ns || nns.startsWith(ns + '/');
        });
    }, [snap, data.kind, data.name]);

    const states = new Map();
    for (const n of members) {
        const s = n.member_id ? getStatusString(nodes.value.get(n.member_id)?.status) : n.role;
        states.set(s, (states.get(s) || 0) + 1);
    }

    return html`
        <${Header} title=${data.name} subtitle=${data.kind} />
        <div class="graph-panel-section">
            <div class="graph-panel-actions">
                ${graphCollapsed.value?.has(id)
                    ? html`<button class="graph-btn" onClick=${() => groupAction(id, 'expand')}>Expand</button>`
                    : html`<button class="graph-btn" onClick=${() => groupAction(id, 'collapse')}>Collapse</button>`}
                <button class="graph-btn" onClick=${() => groupAction(id, 'expand-all')}>Expand all inside</button>
            </div>
            <div class="graph-panel-summary">
                ${data.kind === 'container' ? 'Container' : 'Namespace'} · ${members.length} nodes
                ${[...states].map(([s, c]) => html` · <span class="state-badge ${s}">${c} ${s}</span>`)}
            </div>
        </div>
        <div class="right-panel-content">
            <div class="graph-panel-list">
                ${members.map(n => html`<${PeerRow} key=${n.fqn} fqn=${n.fqn} idx=${idx} />`)}
            </div>
        </div>
    `;
}

// ─── Topic, service, action ───────────────────────────────────────────────

function ChannelDetail({ kind, name }) {
    const snap = graphSnapshot.value;
    const idx = useMemo(() => indexSnapshot(snap), [snap]);
    const entry = idx[kind].get(name);
    if (!entry) {
        return html`<${Header} title=${name} /><div class="graph-panel-message">No longer on the graph.</div>`;
    }
    const measured = !!snap.traffic && kind === 'topic';
    const sides = kind === 'topic'
        ? [['Publishers', entry.publishers], ['Subscribers', entry.subscribers]]
        : kind === 'service'
            ? [['Servers', entry.servers.map(node => ({ node }))], ['Clients', entry.clients.map(node => ({ node }))]]
            : [['Action servers', entry.servers.map(node => ({ node }))], ['Action clients', entry.clients.map(node => ({ node }))]];
    const t = entry.traffic;
    const flags = new Map();
    if (kind === 'topic') {
        for (const e of [...entry.publishers, ...entry.subscribers]) {
            for (const f of e.traffic?.flags || []) flags.set(f.code + e.node, { ...f, node: e.node });
        }
    }

    return html`
        <${Header} title=${name} subtitle=${kind} badge=${t ? t.status : null} />
        <div class="graph-panel-section">
            <div class="graph-panel-summary">
                ${kind} · ${(entry.types || []).join(', ')}
                ${entry.hidden && html` · hidden`}${entry.infra && html` · infrastructure`}
            </div>
            ${kind === 'topic' && html`
                <div class="graph-panel-summary">
                    ${t
                        ? html`${formatRate(t.publish_rate_hz)} published · ${t.measured} of ${entry.publishers.length + entry.subscribers.length} endpoints measured`
                        : snap.traffic ? 'Not measured: no endpoint of it belongs to this run' : 'Traffic not measured (interception off)'}
                </div>
            `}
            ${[...flags.values()].map(f => html`
                <div class="graph-panel-flag flag-${f.kind}">${f.node}: ${f.message}</div>
            `)}
        </div>
        <div class="right-panel-content">
            <div class="graph-panel-list">
                ${sides.map(([label, list]) => html`
                    <div class="topic-detail-label">${label} (${list.length})</div>
                    ${list.length
                        ? list.map(e => html`<${PeerRow} key=${label + e.node} fqn=${e.node} idx=${idx}
                            qos=${e.qos} traffic=${e.traffic} measured=${measured} />`)
                        : html`<div class="topic-endpoint-none">None</div>`}
                `)}
            </div>
        </div>
    `;
}

// ─── Topics between two collapsed boxes ───────────────────────────────────

function BundleDetail({ data }) {
    const snap = graphSnapshot.value;
    const idx = useMemo(() => indexSnapshot(snap), [snap]);
    const label = (gid) => gid.replace(/^g:(ns|c):/, '');
    return html`
        <${Header} title=${label(data.source) + ' \u2192 ' + label(data.target)} />
        <div class="graph-panel-summary">${data.names.length} topics between two collapsed groups</div>
        <div class="right-panel-content">
            <div class="graph-panel-list">
                ${data.names.map(name => {
                    const t = idx.topic.get(name);
                    return html`
                        <div key=${name} class="topic-row">
                            <div class="topic-row-header" ...${clickable(() => {
                                graphSelectedElement.value = { type: 'topic', id: name, data: { kind: 'topic', name } };
                            })}>
                                <span class="topic-name" title=${name}>${name}</span>
                                <span class="topic-type">${(t?.types || []).join(', ')}</span>
                                ${t?.traffic && html`<span class="traffic-badge traffic-${t.traffic.status}">${formatRate(t.traffic.publish_rate_hz)}</span>`}
                            </div>
                        </div>
                    `;
                })}
            </div>
        </div>
    `;
}

// ─── Panel ─────────────────────────────────────────────────────────────────

export function GraphPanel() {
    const sel = graphSelectedElement.value;
    const isOpen = graphPanelOpen.value;
    const [tall, setTall] = useState(false);

    useEscape(() => graphPanelOpen.value, close);

    if (!isOpen) return null;

    let content;
    if (!sel) {
        content = html`
            <div class="right-panel-header">
                <span class="right-panel-title">Inspect</span>
                <button class="panel-close-btn" onClick=${() => { graphPanelOpen.value = false; }}>×</button>
            </div>
            <div class="graph-panel-hint">
                <div>Click or tap a node, a box, a topic or an edge to inspect it. Double-click or double-tap a box to collapse or expand it.</div>
            </div>
        `;
    } else if (sel.type === 'node') {
        content = html`<${NodeDetail} key=${sel.id} data=${sel.data} />`;
    } else if (sel.type === 'group') {
        content = html`<${GroupDetail} key=${sel.id} id=${sel.id} data=${sel.data} />`;
    } else if (sel.type === 'bundle') {
        content = html`<${BundleDetail} key=${sel.id} data=${sel.data} />`;
    } else {
        content = html`<${ChannelDetail} key=${sel.type + sel.id} kind=${sel.type} name=${sel.id} />`;
    }

    // On a phone the panel is a bottom sheet; its handle makes it taller or
    // shorter. The graph above it does not move either way.
    return html`
        <div class="right-panel open graph-panel ${tall ? 'tall' : ''}">
            <button class="sheet-handle" aria-label=${tall ? 'Make the panel shorter' : 'Make the panel taller'}
                onClick=${() => setTall(!tall)}><span></span></button>
            ${content}
        </div>
    `;
}
