// play_launch web UI — Preact app entry point.

import { render } from './vendor/preact.module.js';
import { useState, useEffect } from './vendor/hooks.module.js';
import { html } from './html.js';
import * as store from './store.js';
import './sse.js'; // side-effect: connects SSE, populates store
import './router.js'; // side-effect: the page and selection in the URL hash
import { Header } from './components/Header.js';
import { NodeList } from './components/NodeList.js';
import { RightPanel } from './components/RightPanel.js';
import { GraphPanel } from './components/GraphPanel.js';
import { PanelResizer } from './components/PanelResizer.js';
import { DiagnosticsView } from './components/DiagnosticsView.js';
import { LaunchTreeView } from './components/LaunchTreeView.js';
import { LaunchPanel } from './components/LaunchPanel.js';
import { EntitiesView } from './components/EntitiesView.js';
import { HealthView } from './components/HealthView.js';
import { ChainsView } from './components/ChainsView.js';
import { clickable } from './a11y.js';
import { Toasts } from './components/Toasts.js';

// Initialize theme
const savedTheme = localStorage.getItem('theme') ||
    (window.matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light');
store.theme.value = savedTheme;
document.documentElement.setAttribute('data-theme', savedTheme);

// Watch for system theme changes
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', e => {
    if (!localStorage.getItem('theme')) {
        const t = e.matches ? 'dark' : 'light';
        store.theme.value = t;
        document.documentElement.setAttribute('data-theme', t);
    }
});

/**
 * The Graph page, loaded the first time it is opened (#272). GraphView
 * brings Cytoscape and ELK (about 0.6 MB of the 0.8 MB a first load fetched
 * on a slow link), and no other page uses them, so they are fetched only
 * then, and kept for the rest of the session.
 */
let graphView = null;
function LazyGraphView() {
    const [View, setView] = useState(() => graphView);
    // The failure, when the import did not complete (a slow or dropped link
    // is the likely case), and how many tries so far: a retry bumps it.
    const [failed, setFailed] = useState(null);
    const [attempt, setAttempt] = useState(0);
    useEffect(() => {
        if (View) return undefined;
        let live = true;
        setFailed(null);
        // A retry asks for the module again under another URL: a failed
        // dynamic import is cached by the browser for that URL.
        const url = attempt === 0 ? './components/GraphView.js' : `./components/GraphView.js?retry=${attempt}`;
        import(url).then((m) => {
            graphView = m.GraphView;
            if (live) setView(() => m.GraphView);
        }).catch((err) => {
            console.error('[graph] the graph view did not load:', err);
            if (live) setFailed(String((err && err.message) || err));
        });
        return () => { live = false; };
    }, [attempt]);
    if (View) return html`<${View} />`;
    if (failed) {
        return html`
            <div class="graph-loading graph-load-failed">
                <div>The graph did not load: ${failed}</div>
                <button class="graph-btn" onClick=${() => setAttempt((n) => n + 1)}>Try again</button>
            </div>`;
    }
    return html`<div class="graph-loading">Loading the graph…</div>`;
}

/** Blocking overlay shown when SSE connection is lost (not on initial load). */
function ConnectionOverlay() {
    const connState = store.connected.value;
    if (connState === null || connState === true) { return null; }

    return html`
        <div class="connection-overlay">
            <div class="connection-overlay-content">
                <div class="connection-spinner"></div>
                <div class="connection-text">Connection lost</div>
                <div class="connection-subtext">Waiting for server...</div>
            </div>
        </div>
    `;
}

/** Persistent failure banner (phase-52.3): shown while any member is
 * failed; click jumps to the node list filtered to failures. */
function FailureBanner() {
    const failed = store.nodeList.value.filter(
        n => store.getStatusString(n.status) === 'failed');
    if (failed.length === 0) { return null; }
    const shown = failed.slice(0, 4).map(n => n.name).join(', ');
    const more = failed.length > 4 ? ` +${failed.length - 4} more` : '';
    return html`
        <div class="failure-banner" title="Show failed members"
            ...${clickable(() => {
                store.statusFacet.value = 'failed';
                store.currentView.value = 'nodes';
            })}>
            <span class="failure-banner-icon">${'⚠'}</span>
            <span>${failed.length} member${failed.length > 1 ? 's' : ''} failed: ${shown}${more}</span>
        </div>
    `;
}

function App() {
    const view = store.currentView.value;
    const launchPanelOpen = view === 'launch-tree' && store.launchTreeSelection.value !== null;
    const isOpen = view === 'graph' ? store.graphPanelOpen.value
        : view === 'launch-tree' ? launchPanelOpen
        : store.nodePanelOpen.value;

    return html`
        <${Header} />
        <${FailureBanner} />
        <div class="main-container">
            <div class="left-panel ${isOpen ? 'with-sidebar' : ''}"
                 style=${{ display: view === 'nodes' ? '' : 'none' }}>
                <${NodeList} />
            </div>
            <div class="left-panel"
                 style=${{ display: view === 'diagnostics' ? '' : 'none' }}>
                <${DiagnosticsView} />
            </div>
            ${view === 'graph' && html`
                <div class="left-panel graph-container ${isOpen ? 'with-sidebar' : ''}">
                    <${LazyGraphView} />
                </div>
            `}
            <div class="left-panel ${isOpen ? 'with-sidebar' : ''}"
                 style=${{ display: view === 'launch-tree' ? '' : 'none' }}>
                <${LaunchTreeView} />
            </div>
            ${view === 'health' && html`
                <div class="left-panel">
                    <${HealthView} />
                </div>
            `}
            ${view === 'entities' && html`
                <div class="left-panel ${isOpen ? 'with-sidebar' : ''}">
                    <${EntitiesView} />
                </div>
            `}
            ${view === 'chains' && html`
                <div class="left-panel">
                    <${ChainsView} />
                </div>
            `}
            ${view === 'graph' ? html`
                <${PanelResizer} />
                <${GraphPanel} />
            ` : view === 'launch-tree' ? html`
                <${PanelResizer} />
                <${LaunchPanel} />
            ` : view === 'nodes' || view === 'entities' ? html`
                <${PanelResizer} />
                <${RightPanel} />
            ` : null}
        </div>
        <${ConnectionOverlay} />
        <${Toasts} />
    `;
}

// Mount the app
render(html`<${App} />`, document.getElementById('app'));

// Everything below the header is placed at its REAL height (`--header-height`).
// The layout assumed 50 px; on a phone the header is about twice that, and
// since the header is drawn above the main container, it covered the top of
// every page and the side panel's title and close button, leaving no way out
// of a panel.
const headerEl = document.querySelector('header');
if (headerEl) {
    const setHeaderHeight = () => document.documentElement.style.setProperty(
        '--header-height', headerEl.getBoundingClientRect().height + 'px');
    setHeaderHeight();
    new ResizeObserver(setHeaderHeight).observe(headerEl);
}

// Expose store on window for debugging (browser console: store.nodes.value)
/** @type {any} */ (window).store = store;

console.debug('[app] play_launch Preact app initialized');
