// DiagnosticsView component — sortable, filterable diagnostics table.

import { useState, useEffect, useCallback, useMemo } from '../vendor/hooks.module.js';
import { html } from '../html.js';
import { diagnostics, currentView } from '../store.js';
import { usePoll, pageVisible } from '../hooks.js';
import { clickable } from '../a11y.js';
import { orderDiagnostics, LEVEL_FILTER_OPTIONS } from './diagnostics-model.js';
import { nextSnapshot } from '../patch.js';

const LEVEL_FILTER_LABEL = {
    ALL: 'All levels', STALE: 'Stale and worse', WARNING: 'Warning and worse', ERROR: 'Errors only',
};

function formatRelativeTime(timestamp) {
    const now = new Date();
    const date = new Date(timestamp);
    const seconds = Math.floor((now.getTime() - date.getTime()) / 1000);
    if (seconds < 10) return 'just now';
    if (seconds < 60) return seconds + 's ago';
    const minutes = Math.floor(seconds / 60);
    if (minutes < 60) return minutes + 'm ago';
    const hours = Math.floor(minutes / 60);
    if (hours < 24) return hours + 'h ago';
    const days = Math.floor(hours / 24);
    if (days < 7) return days + 'd ago';
    return Math.floor(days / 7) + 'w ago';
}

function DiagValues({ values }) {
    if (!values || Object.keys(values).length === 0) return html`<span>-</span>`;
    const entries = Object.entries(values);

    if (entries.length === 1) {
        const [key, value] = entries[0];
        let formatted;
        try {
            const parsed = JSON.parse(value);
            formatted = html`<pre class="diagnostic-json-value">${JSON.stringify(parsed, null, 2)}</pre>`;
        } catch {
            formatted = value;
        }
        return html`<div class="value-inline"><strong>${key}:</strong> ${formatted}</div>`;
    }

    return html`
        <div class="value-structured">
            ${entries.map(([key, value]) => {
                let formatted;
                try {
                    const parsed = JSON.parse(value);
                    formatted = html`<pre class="diagnostic-json-value">${JSON.stringify(parsed, null, 2)}</pre>`;
                } catch {
                    formatted = value;
                }
                return html`
                    <div class="value-entry">
                        <span class="value-key">${key}:</span>
                        <span class="value-content">${formatted}</span>
                    </div>
                `;
            })}
        </div>
    `;
}

/** Level-over-time strip for one diagnostic (phase 62 W3).
 *
 * Answers "was it flapping, or did it fail once" — which neither the table nor
 * the CSV answers without a spreadsheet.
 *
 * Segments are proportional to time spent at each level, so a fault lasting a
 * single publish interval is a sliver rather than an equal share. It is still
 * drawn: a minimum width keeps a 100 ms ERROR visible beside an hour of OK,
 * because "briefly failed" and "never failed" must not look alike. That
 * momentary fault surviving at all is the W1 debounce fix's payoff.
 *
 * When `dropped` is non-zero the buffer truncated and the strip says so — a
 * silently truncated strip implies a quiet period that never happened.
 */
function LevelStrip({ history }) {
    if (!history || !history.transitions || history.transitions.length === 0) {
        return html`<span class="strip-empty" title="No level change recorded">-</span>`;
    }
    const t = history.transitions;
    const start = new Date(t[0].at).getTime();
    const end = Date.now();
    const span = Math.max(end - start, 1);
    const segs = t.map((tr, i) => {
        const from = new Date(tr.at).getTime();
        const to = i + 1 < t.length ? new Date(t[i + 1].at).getTime() : end;
        return {
            level: String(tr.level).toLowerCase(),
            pct: Math.max(((to - from) / span) * 100, 0.8),
            at: tr.at,
        };
    });
    const note = `${t.length} transition(s)` + (history.dropped ? `, ${history.dropped} dropped` : '');
    return html`
        <div class="level-strip" title=${note}>
            ${segs.map((sg, i) => html`
                <span key=${i} class=${'level-seg level-seg-' + sg.level}
                      style=${{ width: sg.pct + '%' }}
                      title=${sg.level.toUpperCase() + ' from ' + sg.at}></span>
            `)}
            ${history.dropped > 0 && html`
                <span class="strip-truncated"
                      title=${history.dropped + ' earlier transition(s) fell outside the buffer - this is not the whole run'}>+${history.dropped}</span>
            `}
        </div>
    `;
}

export function DiagnosticsView() {
    const [sortCol, setSortCol] = useState('level');
    const [sortDir, setSortDir] = useState('desc');
    const [levelFilter, setLevelFilter] = useState('ALL');
    const [filterTerm, setFilterTerm] = useState('');
    // Rows whose values are shown. On a phone a row is a card and its values
    // are folded until tapped; on a wide screen they are always shown.
    const [open, setOpen] = useState(() => new Set());
    const toggleOpen = useCallback((key) => {
        setOpen(prev => {
            const next = new Set(prev);
            if (next.has(key)) next.delete(key); else next.add(key);
            return next;
        });
    }, []);

    const view = currentView.value;
    const diags = diagnostics.value;

    // Stream diagnostics while the view is active.
    //
    // This was a 5 s poll, which put an ERROR on screen up to five seconds
    // after the system raised it. The server pushes on every level change and
    // once a second otherwise — the tick is what surfaces a publisher that has
    // gone silent, since silence raises no change event.
    // Not while the tab is hidden (phase 105 W4).
    const visible = pageVisible.value;
    useEffect(() => {
        if (view !== 'diagnostics' || !visible) return;

        // The whole table on connect, then `patch` events with what changed
        // (#272); `current` is the table the patches apply to. A patch that
        // does not apply reopens the stream for a full table, so the page
        // never stays stale in silence.
        let current = null;
        let es = null;
        const open = () => {
            es = new EventSource('/api/diagnostics/stream');
            es.onmessage = (e) => {
                if (e.data === 'keep-alive') return;
                try {
                    current = JSON.parse(e.data);
                    diagnostics.value = current.diagnostics || [];
                } catch (err) {
                    console.error('Error parsing diagnostics event:', err);
                }
            };
            es.addEventListener('patch', (e) => {
                const next = nextSnapshot(current, e.data);
                if (next === null) {
                    console.warn('[diagnostics] a patch did not apply; reopening for the full table');
                    current = null;
                    es.close();
                    open();
                    return;
                }
                current = next;
                diagnostics.value = current.diagnostics || [];
            });
            // EventSource reconnects on its own; log once rather than per retry.
            es.onerror = () => console.debug('[diagnostics] stream interrupted, reconnecting');
        };
        open();

        return () => es.close();
    }, [view, visible]);

    // Level history for the strips. Polled at 2 s rather than streamed: it
    // changes only when a level changes, the stream already fires then, and a
    // second SSE channel for a few hundred transitions would be more moving
    // parts than the thing is worth.
    const history = usePoll(view === 'diagnostics' ? '/api/diagnostics/history' : null, 2000).data || {};

    const toggleSort = useCallback((col) => {
        setSortCol(prev => {
            if (prev === col) {
                setSortDir(d => d === 'asc' ? 'desc' : 'asc');
                return col;
            }
            setSortDir(col === 'level' ? 'desc' : 'asc');
            return col;
        });
    }, []);

    const sorted = useMemo(
        () => orderDiagnostics(diags, { sortCol, sortDir, levelFilter, filterTerm }),
        [diags, sortCol, sortDir, levelFilter, filterTerm],
    );

    const sortClass = (col) => {
        if (sortCol !== col) return 'sortable';
        return sortDir === 'asc' ? 'sorted-asc' : 'sorted-desc';
    };

    return html`
        <div class="diagnostics-view" style=${{ display: view === 'diagnostics' ? 'block' : 'none' }}>
            <div class="diagnostics-header">
                <h2 style="margin:0;">System Diagnostics</h2>
                <select class="diag-level-select" value=${levelFilter}
                    onChange=${(e) => setLevelFilter(e.target.value)}>
                    ${LEVEL_FILTER_OPTIONS.map(l => html`<option key=${l} value=${l}>${LEVEL_FILTER_LABEL[l]}</option>`)}
                </select>
                <input type="text" class="diagnostics-search" placeholder="Filter diagnostics..."
                    value=${filterTerm} onInput=${(e) => setFilterTerm(e.target.value)} />
            </div>
            <table class="diagnostics-table">
                <thead>
                    <tr>
                        <th class=${sortClass('hardware_id')} ...${clickable(() => toggleSort('hardware_id'), null)}>Hardware ID</th>
                        <th class=${sortClass('name')} ...${clickable(() => toggleSort('name'), null)}>Name</th>
                        <th class=${sortClass('level')} ...${clickable(() => toggleSort('level'), null)}>Level</th>
                        <th title="Level over time — was it flapping, or did it fail once">History</th>
                        <th>Message</th>
                        <th>Values</th>
                        <th class=${sortClass('timestamp')} ...${clickable(() => toggleSort('timestamp'), null)}>Last Seen</th>
                    </tr>
                </thead>
                <tbody>
                    ${sorted.length === 0 && html`
                        <tr><td colspan="7" class="no-diagnostics">No diagnostics available</td></tr>
                    `}
                    ${sorted.map(diag => {
                        const key = diag.hardware_id + '/' + diag.name;
                        const nValues = diag.values ? Object.keys(diag.values).length : 0;
                        return html`
                        <tr key=${key} class=${'diag-row diag-row-' + diag.level.toLowerCase() + (open.has(key) ? ' open' : '')}>
                            <td class="diag-hw">${diag.hardware_id}</td>
                            <td class="diag-name">${diag.name}</td>
                            <td class="diag-level-cell"><span class="diag-level diag-level-${diag.level.toLowerCase()}">${diag.level}</span></td>
                            <td class="diag-strip"><${LevelStrip} history=${history[key]} /></td>
                            <td class="diag-message">${diag.message || ''}</td>
                            <td class="diag-values">
                                ${nValues > 0 && html`
                                    <button class="diag-values-toggle" aria-expanded=${open.has(key)}
                                        onClick=${() => toggleOpen(key)}>
                                        ${open.has(key) ? 'Hide' : 'Show'} ${nValues} value${nValues === 1 ? '' : 's'}
                                    </button>`}
                                <div class="diag-values-body"><${DiagValues} values=${diag.values} /></div>
                            </td>
                            <td class="diag-timestamp">${formatRelativeTime(diag.timestamp)}</td>
                        </tr>
                    `;
                    })}
                </tbody>
            </table>
        </div>
    `;
}
