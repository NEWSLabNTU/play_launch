// The top of the Health page: the run at a glance, each figure a link to
// the page with its details. It is what the header's badges show on a wide
// screen, and the only place a phone shows them (the header hides them
// there to stay two rows).

import { html } from '../html.js';
import {
    currentView, healthSummary, diagnosticCounts, systemMetrics,
    graphSelectedElement, statusFacet, nodeList, getStatusString,
} from '../store.js';
import { clickable } from '../a11y.js';

/** Open the Nodes page with a status facet. */
function toNodes(facet) {
    statusFacet.value = facet;
    graphSelectedElement.value = null;
    currentView.value = 'nodes';
}

/** Level class for a percentage: ok under 60, warn under 85, else bad. */
function pctLevel(p) {
    if (p >= 85) return 'bad';
    if (p >= 60) return 'warn';
    return 'ok';
}

function Tile({ label, value, sub, level, onOpen, title }) {
    return html`
        <div class=${'hl-tile' + (level ? ' hl-tile-' + level : '') + (onOpen ? ' hl-tile-link' : '')}
            title=${title || ''} ...${onOpen ? clickable(onOpen) : {}}>
            <div class="hl-tile-label">${label}</div>
            <div class="hl-tile-value">${value}</div>
            ${sub && html`<div class="hl-tile-sub">${sub}</div>`}
        </div>
    `;
}

export function HealthOverview() {
    const hs = healthSummary.value;
    const d = diagnosticCounts.value;
    const m = systemMetrics.value;
    let failed = 0;
    for (const n of nodeList.value) {
        if (getStatusString(n.status) === 'failed') failed++;
    }

    const tiles = [
        html`<${Tile} key="nodes" label="Nodes"
            value=${`${hs.nodes_running}/${hs.nodes_total}`}
            sub=${failed > 0 ? `${failed} failed` : 'running'}
            level=${failed > 0 ? 'bad' : (hs.nodes_running < hs.nodes_total ? 'warn' : 'ok')}
            title=${failed > 0 ? 'Show the failed members' : 'Show every member'}
            onOpen=${() => toNodes(failed > 0 ? 'failed' : 'all')} />`,
    ];
    if (hs.containers_total > 0) {
        tiles.push(html`<${Tile} key="containers" label="Containers"
            value=${`${hs.containers_running}/${hs.containers_total}`} sub="running"
            level=${hs.containers_running < hs.containers_total ? 'warn' : 'ok'}
            title="Show every member" onOpen=${() => toNodes('all')} />`);
    }
    if (hs.composable_total > 0) {
        tiles.push(html`<${Tile} key="composables" label="Composables"
            value=${`${hs.composable_loaded}/${hs.composable_total}`} sub="loaded"
            level=${hs.composable_loaded < hs.composable_total ? 'warn' : 'ok'}
            title="Show every member" onOpen=${() => toNodes('all')} />`);
    }
    if (d && d.ok + d.warning + d.error + d.stale > 0) {
        const parts = [];
        if (d.warning) parts.push(`${d.warning} warn`);
        if (d.stale) parts.push(`${d.stale} stale`);
        parts.push(`${d.ok} OK`);
        tiles.push(html`<${Tile} key="diagnostics" label="Diagnostics"
            value=${`${d.error} error${d.error === 1 ? '' : 's'}`} sub=${parts.join(' · ')}
            level=${d.error > 0 ? 'bad' : (d.warning > 0 ? 'warn' : 'ok')}
            title="Show the diagnostics, errors first"
            onOpen=${() => { currentView.value = 'diagnostics'; }} />`);
    }
    if (m) {
        const mem = m.memory_total_bytes > 0 ? (m.memory_used_bytes / m.memory_total_bytes) * 100 : 0;
        tiles.push(html`<${Tile} key="cpu" label="CPU" value=${`${m.cpu_percent.toFixed(0)}%`}
            sub="host" level=${pctLevel(m.cpu_percent)} />`);
        tiles.push(html`<${Tile} key="mem" label="Memory" value=${`${mem.toFixed(0)}%`}
            sub="host" level=${pctLevel(mem)} />`);
        if (m.gpu_utilization_percent != null) {
            tiles.push(html`<${Tile} key="gpu" label="GPU"
                value=${`${m.gpu_utilization_percent.toFixed(0)}%`} sub="host"
                level=${pctLevel(m.gpu_utilization_percent)} />`);
        }
    }
    return html`<div class="hl-overview" aria-label="Run summary">${tiles}</div>`;
}
