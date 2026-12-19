// TopicsTab — a node's endpoints, as `ros2 node info` groups them (phase 108).
//
// Read from the graph snapshot (`/api/graph` v2), the same data the graph
// view draws, so the two cannot disagree. Hidden names (a segment starting
// with `_`) and infrastructure (rosout, parameter events and services, tf,
// clock, diagnostics) are off by default; with both on, the lists are
// `ros2 node info --include-hidden`.

import { useState, useCallback, useMemo, useEffect } from '../vendor/hooks.module.js';
import { html } from '../html.js';
import {
    nodes, getStatusString, selectedNode, nodePanelOpen, graphPanelOpen, graphSnapshot,
    graphViewers, currentView, launchTreeSelection,
} from '../store.js';
import { clickable } from '../a11y.js';
import { indexSnapshot, nodesOfMember, endpointsOf, endpointStatus, formatRate } from './graph-model.js';

/** QoS badge — short label with tooltip. */
function QosBadge({ label, title, variant }) {
    return html`<span class="qos-badge qos-${variant}" title=${title}>${label}</span>`;
}

/** Render QoS badges from a QosSummary object. */
export function QosBadges({ qos }) {
    if (!qos) return null;
    const badges = [];
    if (qos.reliability === 'reliable') {
        badges.push(html`<${QosBadge} label="REL" title="Reliable" variant="reliable" />`);
    } else if (qos.reliability === 'best_effort') {
        badges.push(html`<${QosBadge} label="BE" title="Best Effort" variant="besteffort" />`);
    }
    if (qos.durability === 'transient_local') {
        badges.push(html`<${QosBadge} label="TL" title="Transient Local" variant="transient" />`);
    } else if (qos.durability === 'volatile') {
        badges.push(html`<${QosBadge} label="VOL" title="Volatile" variant="volatile" />`);
    }
    if (qos.history) {
        const m = qos.history.match(/keep_last\((\d+)\)/);
        if (m) {
            badges.push(html`<${QosBadge} label="KL(${m[1]})" title="Keep Last ${m[1]}" variant="history" />`);
        } else if (qos.history === 'keep_all') {
            badges.push(html`<${QosBadge} label="KA" title="Keep All" variant="history" />`);
        }
    }
    return html`<span class="qos-badges">${badges}</span>`;
}

/** One endpoint's measured traffic, compact. */
export function TrafficBadge({ traffic, measured }) {
    const status = endpointStatus(traffic, measured);
    if (status === 'unmeasured') return null;
    const flags = (traffic?.flags || []).map(f => f.kind + ': ' + f.message).join('\n');
    const title = [
        traffic?.messages != null ? traffic.messages + ' messages' : null,
        traffic?.since_last_s != null ? 'last ' + traffic.since_last_s.toFixed(1) + ' s ago' : null,
        traffic?.latency_p95_ms != null ? 'latency p95 ' + traffic.latency_p95_ms.toFixed(1) + ' ms' : null,
        flags || null,
    ].filter(Boolean).join('\n');
    return html`<span class="traffic-badge traffic-${status}" title=${title}>
        ${formatRate(traffic?.rate_hz)}
        ${traffic?.latency_p95_ms != null && html` · p95 ${traffic.latency_p95_ms.toFixed(0)} ms`}
    </span>`;
}

/** Go to a node: on the graph page, select it there; elsewhere its member. */
export function jumpTo(fqn, memberId) {
    if (currentView.value === 'graph') {
        document.dispatchEvent(new CustomEvent('graph-jump', { detail: fqn }));
        return;
    }
    if (!memberId) return;
    if (currentView.value === 'launch-tree') {
        launchTreeSelection.value = { type: 'node', name: memberId };
        return;
    }
    selectedNode.value = memberId;
    const po = currentView.value === 'graph' ? graphPanelOpen : nodePanelOpen;
    po.value = true;
    requestAnimationFrame(() => {
        const el = document.querySelector(`[data-node="${CSS.escape(memberId)}"]`);
        if (el) el.scrollIntoView({ behavior: 'smooth', block: 'center' });
    });
}

/** A row naming another node at the far end of an endpoint. */
export function PeerRow({ fqn, idx, qos, traffic, measured }) {
    const node = idx.nodes.get(fqn);
    return html`
        <div class="topic-endpoint">
            <span class="endpoint-fqn" title=${node?.member_id || 'not started by this run'}>${fqn}</span>
            <${QosBadges} qos=${qos} />
            <${TrafficBadge} traffic=${traffic} measured=${measured} />
            ${(node?.member_id || currentView.value === 'graph') && html`
                <button class="btn-jump" onClick=${(e) => { e.stopPropagation(); jumpTo(fqn, node?.member_id); }}>Jump</button>
            `}
        </div>
    `;
}

/** One topic, service or action of the node, expandable to its far side. */
function EndpointRow({ kind, name, side, mine, idx, snap }) {
    const [expanded, setExpanded] = useState(false);
    const entry = idx[kind].get(name);
    if (!entry) return null;
    const types = (entry.types || []).join(', ');
    const measured = !!snap.traffic && kind === 'topic';

    let own = null;
    let peers;
    if (kind === 'topic') {
        const ownSide = side === 'out' ? entry.publishers : entry.subscribers;
        own = ownSide.find(e => mine.has(e.node)) || null;
        peers = (side === 'out' ? entry.subscribers : entry.publishers)
            .map(e => ({ fqn: e.node, qos: e.qos, traffic: e.traffic }));
    } else {
        peers = (side === 'out' ? entry.servers : entry.clients).map(fqn => ({ fqn }));
    }
    const peerLabel = {
        topic: side === 'out' ? 'Subscribers' : 'Publishers',
        service: side === 'out' ? 'Servers' : 'Clients',
        action: side === 'out' ? 'Action servers' : 'Action clients',
    }[kind];
    const dangling = peers.length === 0;

    return html`
        <div class="topic-row">
            <div class="topic-row-header" ...${clickable(() => setExpanded(!expanded))}>
                <span class="topic-expand">${expanded ? '▼' : '▶'}</span>
                <span class="topic-name" title=${name}>${name}</span>
                <span class="topic-type" title=${types}>${types}</span>
                ${own && html`<${QosBadges} qos=${own.qos} />`}
                ${own && html`<${TrafficBadge} traffic=${own.traffic} measured=${measured} />`}
                <span class="topic-counts">${peers.length} ${peerLabel.toLowerCase()}</span>
                ${dangling && html`<span class="topic-dangling" title="No ${peerLabel.toLowerCase()}">!</span>`}
            </div>
            ${expanded && html`
                <div class="topic-row-detail">
                    <div class="topic-detail-label">${peerLabel}:</div>
                    ${peers.length > 0
                        ? peers.map(p => html`<${PeerRow} key=${p.fqn} ...${p} idx=${idx} measured=${measured} />`)
                        : html`<div class="topic-endpoint-none">None</div>`}
                </div>
            `}
        </div>
    `;
}

function SectionHeader({ title, count, collapsed, onToggle, dotClass }) {
    return html`
        <div class="topics-section-header" ...${clickable(onToggle)}>
            <span class="topics-section-arrow">${collapsed ? '▶' : '▼'}</span>
            ${dotClass && html`<span class="endpoint-dot ${dotClass}"></span>`}
            <span class="topics-section-title">${title}</span>
            <span class="topics-section-count">(${count})</span>
        </div>
    `;
}

const SECTIONS = [
    { key: 'publishers', title: 'PUBLISHERS', kind: 'topic', side: 'out', dot: 'endpoint-dot-output' },
    { key: 'subscribers', title: 'SUBSCRIBERS', kind: 'topic', side: 'in', dot: 'endpoint-dot-input' },
    { key: 'servers', title: 'SERVICE SERVERS', kind: 'service', side: 'in' },
    { key: 'clients', title: 'SERVICE CLIENTS', kind: 'service', side: 'out' },
    { key: 'action_servers', title: 'ACTION SERVERS', kind: 'action', side: 'in' },
    { key: 'action_clients', title: 'ACTION CLIENTS', kind: 'action', side: 'out' },
];

/** A set of graph nodes' endpoints, sectioned as `ros2 node info`. */
export function EndpointSections({ fqns }) {
    const snap = graphSnapshot.value;
    const [showInfra, setShowInfra] = useState(false);
    const [showHidden, setShowHidden] = useState(false);
    const [collapsedSections, setCollapsedSections] = useState(new Set());
    const idx = useMemo(() => indexSnapshot(snap), [snap]);
    const mine = useMemo(() => new Set(fqns), [fqns.join('\n')]);
    const lists = useMemo(
        () => endpointsOf(fqns.map(f => idx.nodes.get(f)).filter(Boolean)),
        [idx, mine],
    );

    const toggleSection = useCallback((section) => {
        setCollapsedSections(prev => {
            const next = new Set(prev);
            if (next.has(section)) next.delete(section); else next.add(section);
            return next;
        });
    }, []);

    if (!snap) return html`<div class="topics-tab-message">No graph data yet</div>`;

    const shown = (kind, name) => {
        const e = idx[kind].get(name);
        if (!e) return false;
        if (e.hidden && !showHidden) return false;
        if (e.infra && !showInfra) return false;
        return true;
    };

    return html`
        <div class="topics-tab">
            <div class="topics-toolbar">
                <label class="topics-infra-toggle" title="rosout, parameter events, tf, clock, diagnostics, parameter services">
                    <input type="checkbox" checked=${showInfra}
                        onChange=${(e) => setShowInfra(e.target.checked)} />
                    Infrastructure
                </label>
                <label class="topics-infra-toggle" title="Names with a segment starting with _ (ros2 node info --include-hidden)">
                    <input type="checkbox" checked=${showHidden}
                        onChange=${(e) => setShowHidden(e.target.checked)} />
                    Hidden
                </label>
                ${fqns.length > 1 && html`<span class="topics-note">${fqns.length} nodes: ${fqns.join(', ')}</span>`}
            </div>
            <div class="topics-sections">
                ${SECTIONS.map(s => {
                    const names = lists[s.key].filter(n => shown(s.kind, n));
                    if (names.length === 0 && s.kind !== 'topic') return null;
                    return html`
                        <${SectionHeader} key=${s.key} title=${s.title} count=${names.length}
                            collapsed=${collapsedSections.has(s.key)}
                            onToggle=${() => toggleSection(s.key)} dotClass=${s.dot} />
                        ${!collapsedSections.has(s.key) && names.map(n => html`
                            <${EndpointRow} key=${s.key + n} kind=${s.kind} name=${n} side=${s.side}
                                mine=${mine} idx=${idx} snap=${snap} />
                        `)}
                    `;
                })}
            </div>
        </div>
    `;
}

/** The Topics tab of a member: the node(s) it is on the graph. */
export function TopicsTab({ nodeName }) {
    // While shown, keep the graph snapshot refreshing (store.js).
    useEffect(() => {
        graphViewers.value += 1;
        return () => { graphViewers.value -= 1; };
    }, []);

    const snap = graphSnapshot.value;
    const storeNode = nodes.value.get(nodeName);
    const statusStr = getStatusString(storeNode?.status);
    const isRunning = statusStr === 'running' || statusStr === 'loaded';
    const fqns = useMemo(() => nodesOfMember(snap, nodeName).map(n => n.fqn), [snap, nodeName]);

    if (!isRunning) {
        const msg = statusStr === 'pending' || statusStr === 'loading'
            ? 'Waiting for node to start...'
            : 'Node not running';
        return html`<div class="topics-tab-message">${msg}</div>`;
    }
    if (!snap) return html`<div class="topics-tab-message">No graph data yet</div>`;
    if (fqns.length === 0) {
        return html`<div class="topics-tab-message">
            This member's node is not on the ROS graph yet, or its ROS name is not
            known: a node the launch file does not name registers its own name,
            which play_launch learns from interception (on when a contract is in
            force, or with <code>--interception on</code>).
        </div>`;
    }
    return html`<${EndpointSections} fqns=${fqns} />`;
}
