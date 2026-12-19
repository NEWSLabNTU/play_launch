// Open the web UI's graph page in headless Chrome and print what it drew, as
// JSON, for `tests/tests/graph_endpoints.rs`.
//
// Usage: node graph_render.mjs <chrome> <profile-dir> <url> <wait-for-id> [timeout-ms] [phone]
//
// With `phone`, the page is a 390x844 touch screen, and once the node is
// drawn it is tapped: the output's `phone` says whether the side panel
// opened, whether its close button is the element at its own centre (not
// covered by the page header), and whether tapping it closed the panel.
//
// Prints `{ elements, errors }`: every Cytoscape element (id, parent,
// classes, data, bounding box) once `<wait-for-id>` is drawn, and every
// console error, warning and uncaught exception the page raised. Cytoscape
// keeps its instance on its container element (`_cyreg`), so the page needs
// no hook for this.

import { spawn } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';

const [chromeBin, profile, url, waitFor, timeoutMs = '25000', mode = ''] = process.argv.slice(2);
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
const deadline = Date.now() + Number(timeoutMs);

const chrome = spawn(chromeBin, [
    '--headless=new', '--disable-gpu', '--no-sandbox', '--no-first-run',
    `--user-data-dir=${profile}`, '--remote-debugging-port=0',
    '--window-size=1600,1000', 'about:blank',
], {
    stdio: 'ignore',
    detached: true,
    // No D-Bus. On a desktop session Chrome makes a D-Bus call that can go
    // unanswered, and the page's first request then waits out D-Bus's 25 s
    // reply timeout (measured: 25.3 s against a static server, 0.3 s with
    // the buses pointed nowhere).
    env: {
        ...process.env,
        DBUS_SESSION_BUS_ADDRESS: 'disabled:',
        DBUS_SYSTEM_BUS_ADDRESS: 'unix:path=/nonexistent',
    },
});
const stop = (code) => {
    try { process.kill(-chrome.pid, 'SIGTERM'); } catch { /* gone */ }
    process.exit(code);
};
const fail = (msg) => {
    console.log(JSON.stringify({ fatal: msg }));
    stop(1);
};

// Chrome writes the port it chose to DevToolsActivePort.
let port;
while (!port) {
    if (Date.now() > deadline) fail('Chrome did not start');
    try {
        port = readFileSync(join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0];
    } catch { await sleep(100); }
}
let page;
while (!page) {
    if (Date.now() > deadline) fail('no page target');
    try {
        const targets = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
        page = targets.find(t => t.type === 'page');
    } catch { /* not up yet */ }
    if (!page) await sleep(100);
}

const ws = new WebSocket(page.webSocketDebuggerUrl);
await new Promise(r => ws.addEventListener('open', r, { once: true }));
let id = 0;
const pending = new Map();
const errors = [];
ws.addEventListener('message', (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.id && pending.has(msg.id)) {
        pending.get(msg.id)(msg);
        pending.delete(msg.id);
        return;
    }
    if (msg.method === 'Runtime.consoleAPICalled' && ['error', 'warning'].includes(msg.params.type)) {
        const text = msg.params.args.map(a => a.value ?? a.description).join(' ');
        // Cytoscape's notice about the page's own `wheelSensitivity`.
        if (text.includes('custom wheel sensitivity')) return;
        errors.push(msg.params.type + ': ' + msg.params.args.map(a => a.value ?? a.description).join(' '));
    }
    if (msg.method === 'Runtime.exceptionThrown') {
        const d = msg.params.exceptionDetails;
        errors.push('exception: ' + (d.exception?.description || d.text));
    }
});
const send = (method, params = {}) => new Promise(r => {
    const mid = ++id;
    pending.set(mid, r);
    ws.send(JSON.stringify({ id: mid, method, params }));
});
const evaluate = async (expression) => {
    const r = await send('Runtime.evaluate', { expression, returnByValue: true });
    return r.result?.result?.value;
};

await send('Runtime.enable');
await send('Page.enable');
if (mode === 'phone') {
    await send('Emulation.setDeviceMetricsOverride', { width: 390, height: 844, deviceScaleFactor: 2, mobile: true });
    await send('Emulation.setTouchEmulationEnabled', { enabled: true });
}
await send('Page.navigate', { url });
const findCy = `(() => {
    for (const el of document.querySelectorAll('div')) if (el._cyreg && el._cyreg.cy) return el._cyreg.cy;
    return null;
})()`;
const ready = `(() => { const cy = ${findCy}; return !!cy && cy.getElementById(${JSON.stringify(waitFor)}).length > 0; })()`;
while (!(await evaluate(ready))) {
    if (Date.now() > deadline) {
        const seen = await evaluate(`(() => {
            const cy = ${findCy};
            return { href: location.href, hidden: document.hidden, cy: !!cy, ids: cy ? cy.elements().map(e => e.id()).slice(0, 40) : [], body: document.body.innerText.slice(0, 600) };
        })()`);
        console.log(JSON.stringify({ fatal: `${waitFor} never drawn`, seen, errors }));
        stop(1);
    }
    await sleep(250);
}
// Let a second snapshot or layout land before reading.
await sleep(1500);
const elements = await evaluate(`(() => {
    const cy = ${findCy};
    return cy.elements().map(e => {
        const out = { id: e.id(), group: e.group(), classes: e.classes().join(' '), data: e.data() };
        if (e.isNode()) {
            out.parent = e.data('parent') || null;
            const b = e.boundingBox({ includeLabels: false, includeOverlays: false });
            out.bb = { x1: b.x1, y1: b.y1, x2: b.x2, y2: b.y2 };
        }
        return out;
    });
})()`);
let phone = null;
if (mode === 'phone') {
    await evaluate(`${findCy}.getElementById(${JSON.stringify(waitFor)}).emit('tap')`);
    await sleep(800);
    phone = await evaluate(`(() => {
        const panel = document.querySelector('.right-panel.open');
        const btn = panel && panel.querySelector('.panel-close-btn');
        if (!btn) return { opened: !!panel, closeReachable: false, closed: false };
        const b = btn.getBoundingClientRect();
        const hit = document.elementFromPoint((b.left + b.right) / 2, (b.top + b.bottom) / 2);
        const closeReachable = !!hit && (hit === btn || btn.contains(hit));
        if (closeReachable) hit.click();
        return { opened: true, closeReachable, closeRect: [b.left, b.top, b.right, b.bottom], hit: hit ? hit.tagName + '.' + hit.className : null };
    })()`);
    if (phone.closeReachable) {
        await sleep(500);
        phone.closed = await evaluate(`!document.querySelector('.right-panel.open')`);
    }
    // A box: its panel is a bottom sheet, the graph stays visible above it,
    // and the sheet's Collapse acts on it.
    await evaluate(`${findCy}.getElementById('g:ns:/ge').emit('tap')`);
    await sleep(800);
    Object.assign(phone, await evaluate(`(() => {
        const panel = document.querySelector('.right-panel.open');
        const graph = document.querySelector('.graph-container');
        const p = panel && panel.getBoundingClientRect();
        const g = graph && graph.getBoundingClientRect();
        const btn = panel && [...panel.querySelectorAll('button')].find(b => b.textContent.trim() === 'Collapse');
        let collapseReachable = false;
        if (btn) {
            const b = btn.getBoundingClientRect();
            const hit = document.elementFromPoint((b.left + b.right) / 2, (b.top + b.bottom) / 2);
            collapseReachable = !!hit && (hit === btn || btn.contains(hit));
        }
        if (collapseReachable) btn.click();
        const cy = ${findCy};
        const ext = cy.extent();
        const bb = cy.getElementById('g:ns:/ge').boundingBox();
        const cx = (bb.x1 + bb.x2) / 2, cyy = (bb.y1 + bb.y2) / 2;
        return {
            boxInView: cx >= ext.x1 && cx <= ext.x2 && cyy >= ext.y1 && cyy <= ext.y2,
            boxSheet: p ? [p.top, p.bottom] : null,
            graphVisible: g ? [g.top, g.bottom] : null,
            graphAboveSheet: !!(p && g && g.height > 150 && g.bottom <= p.top + 1),
            collapseReachable,
        };
    })()`));
    await sleep(1500);
    phone.collapsedByButton = await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed')`);
}
console.log(JSON.stringify({ elements, errors, phone }));
ws.close();
stop(0);
