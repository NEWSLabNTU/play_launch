// The Diagnostics page's order and filters, apart from the page so they
// can be tested (`tests/web/diagnostics-model.test.mjs`).

/** How much a level needs attention: an error first, then a warning, then a
 *  diagnostic gone quiet (stale: its last report may have been fine), then
 *  OK. The default sort is this, highest first; the level filter keeps a
 *  level and every one above it. */
export const LEVEL_PRIORITY = {
    'OK': 0, 'Ok': 0,
    'STALE': 1, 'Stale': 1,
    'WARNING': 2, 'Warning': 2, 'WARN': 2, 'Warn': 2,
    'ERROR': 3, 'Error': 3,
};

export const LEVEL_FILTER_OPTIONS = ['ALL', 'STALE', 'WARNING', 'ERROR'];
/**
 * The rows to show, in order. `sortCol` is `level` (by how much it needs
 * attention, ties by name), `timestamp`, or a text column; `levelFilter`
 * keeps a level and every one above it; `filterTerm` matches the hardware
 * id, name or message.
 */
export function orderDiagnostics(diags, { sortCol = 'level', sortDir = 'desc', levelFilter = 'ALL', filterTerm = '' } = {}) {
    const rank = (d) => LEVEL_PRIORITY[d.level] ?? 0;
    let data = [...diags];
    if (levelFilter !== 'ALL') {
        const min = LEVEL_PRIORITY[levelFilter] ?? 0;
        data = data.filter(d => rank(d) >= min);
    }
    if (filterTerm) {
        const lower = filterTerm.toLowerCase();
        data = data.filter(d => (d.hardware_id + ' ' + d.name + ' ' + (d.message || '')).toLowerCase().includes(lower));
    }
    data.sort((a, b) => {
        let cmp;
        if (sortCol === 'level') {
            cmp = rank(a) - rank(b);
            // Ties read by name, A first, whichever way the levels go.
            if (cmp === 0) return a.name.localeCompare(b.name);
        } else if (sortCol === 'timestamp') {
            cmp = new Date(a.timestamp).getTime() - new Date(b.timestamp).getTime();
        } else {
            cmp = (a[sortCol] || '').localeCompare(b[sortCol] || '');
        }
        return sortDir === 'asc' ? cmp : -cmp;
    });
    return data;
}
