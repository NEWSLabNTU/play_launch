// Open the web UI's graph page in headless Chrome and print what it drew, as
// JSON, for `tests/tests/graph_endpoints.rs`.
//
// Usage: node graph_render.mjs <chrome> <profile-dir> <url> <wait-for-id> [timeout-ms] [phone]
//
// With `phone`, the page is a 390x844 touch screen, and once the node is
// drawn it is tapped: the output's `phone` says whether the side panel
// opened, whether its close button is the element at its own centre (not
// covered by the page header), and whether tapping it closed the panel;
// then the bottom sheet, double tap, one-finger zoom, a single tap, and the
// toolbar's Expand all and Collapse all, each as one boolean or ratio.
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
// Back and Forward step through what the user did (desktop only): select a
// node, then a topic it publishes; Back shows the node again, Back again
// closes the panel, Forward reopens it; collapsing a box and going Back
// expands it again.
let history = null;
if (mode !== 'phone') {
    const panelTitle = `(document.querySelector('.right-panel.open .right-panel-title') || {}).textContent || null`;
    const step = async (js, ms = 800) => { await evaluate(js); await sleep(ms); return evaluate(panelTitle); };
    history = {};
    history.node = await step(`${findCy}.getElementById(${JSON.stringify(waitFor)}).emit('tap')`);
    history.topic = await step(`${findCy}.getElementById('ch:topic:/ge/chatter').emit('tap')`);
    history.back1 = await step('history.back()');
    history.back2 = await step('history.back()');
    history.forward = await step('history.forward()');
    await step(`${findCy}.getElementById('g:ns:/ge').emit('dbltap')`, 2000);
    history.collapsed = await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed')`);
    await step('history.back()', 2000);
    history.expandedByBack = !(await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed')`));
}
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
    // A box: its panel is a bottom sheet, the graph stays visible above it
    // and does not move, and the sheet's Collapse acts on it.
    const viewport = `JSON.stringify([${findCy}.pan(), ${findCy}.zoom()])`;
    const before = await evaluate(viewport);
    await evaluate(`${findCy}.getElementById('g:ns:/ge').emit('tap')`);
    await sleep(800);
    phone.graphStill = (await evaluate(viewport)) === before;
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
        return {
            boxSheet: p ? [p.top, p.bottom] : null,
            graphVisible: g ? [g.top, g.bottom] : null,
            graphAboveSheet: !!(p && g && g.height > 150 && g.bottom <= p.top + 1),
            collapseReachable,
        };
    })()`));
    await sleep(1500);
    phone.collapsedByButton = await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed')`);
    await evaluate(`document.querySelector('.panel-close-btn').click()`);
    await sleep(500);

    // Real touches from here: Chrome's emulated touch screen, so Cytoscape
    // and the page see what a finger produces.
    const touch = async (seq) => {
        for (const [type, pts] of seq) {
            await send('Input.dispatchTouchEvent', { type, touchPoints: pts.map(([x, y], i) => ({ x, y, id: i })) });
            await sleep(16);
        }
    };
    const centreOf = async (id) => evaluate(`(() => {
        const cy = ${findCy};
        const r = cy.container().getBoundingClientRect();
        const b = cy.getElementById(${JSON.stringify(id)}).renderedBoundingBox();
        return [r.left + (b.x1 + b.x2) / 2, r.top + (b.y1 + b.y2) / 2];
    })()`);
    const panelOpen = `!!document.querySelector('.right-panel.open')`;

    // A double tap on a collapsed box expands it, and the sheet does not
    // open in between to take the second touch.
    const [bx, by] = await centreOf('g:ns:/ge');
    await touch([['touchStart', [[bx, by]]], ['touchEnd', []]]);
    await sleep(100);
    await touch([['touchStart', [[bx, by]]], ['touchEnd', []]]);
    await sleep(1500);
    phone.doubleTapExpanded = !(await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed')`));
    phone.doubleTapNoPanel = !(await evaluate(panelOpen));

    // One finger zooms: tap, touch again and drag down.
    const z0 = await evaluate(`${findCy}.zoom()`);
    const [zx, zy] = await evaluate(`(() => { const r = ${findCy}.container().getBoundingClientRect(); return [r.left + r.width / 2, r.top + 40]; })()`);
    await touch([['touchStart', [[zx, zy]]], ['touchEnd', []]]);
    await sleep(100);
    await touch([['touchStart', [[zx, zy]]], ['touchMove', [[zx, zy + 5]]], ['touchMove', [[zx, zy + 60]]],
        ['touchMove', [[zx, zy + 120]]], ['touchEnd', []]]);
    await sleep(600);
    phone.dragZoomRatio = (await evaluate(`${findCy}.zoom()`)) / z0;
    phone.dragZoomNoPanel = !(await evaluate(panelOpen));

    // A single tap opens the sheet, once the double-tap window has passed.
    await evaluate(`document.querySelector('.graph-zoom-btn.fit').click()`);
    await sleep(300);
    const [tx, ty] = await centreOf(waitFor);
    await touch([['touchStart', [[tx, ty]]], ['touchEnd', []]]);
    await sleep(800);
    phone.singleTapOpens = await evaluate(panelOpen);
    await evaluate(`document.querySelector('.panel-close-btn')?.click()`);
    await sleep(500);

    // Every toolbar button is on screen and tappable, and Expand all and
    // Collapse all fit the result to the screen.
    phone.toolbarReachable = await evaluate(`[...document.querySelectorAll('.graph-toolbar button')].every(b => {
        const r = b.getBoundingClientRect();
        if (r.right > innerWidth || r.left < 0) return false;
        const hit = document.elementFromPoint((r.left + r.right) / 2, (r.top + r.bottom) / 2);
        return !!hit && (hit === b || b.contains(hit));
    })`);
    const fits = `(() => { const cy = ${findCy}; const e = cy.extent(); const b = cy.elements().boundingBox();
        return b.x1 >= e.x1 - 1 && b.x2 <= e.x2 + 1 && b.y1 >= e.y1 - 1 && b.y2 <= e.y2 + 1; })()`;
    const button = (t) => `[...document.querySelectorAll('.graph-toolbar button')].find(b => b.textContent.trim() === ${JSON.stringify(t)}).click()`;
    await evaluate(`${findCy}.zoom(3)`);
    await evaluate(button('Collapse all'));
    await sleep(2000);
    phone.collapseAllFits = await evaluate(`${findCy}.getElementById('g:ns:/ge').hasClass('collapsed') && ${fits}`);
    await evaluate(`${findCy}.zoom(3)`);
    await evaluate(button('Expand all'));
    await sleep(2000);
    phone.expandAllFits = await evaluate(`${findCy}.nodes('.collapsed').length === 0 && ${fits}`);
}
// Every page fits the window: nothing makes the page itself scroll
// sideways (a wide table or tree scrolls inside its own box). Measured at
// this run's size, phone or desktop.
// Every page's tab is on screen and is what a tap at its centre hits.
const tabs = await evaluate(`[...document.querySelectorAll('.nav-tab')].map(t => {
    const r = t.getBoundingClientRect();
    const hit = document.elementFromPoint((r.left + r.right) / 2, (r.top + r.bottom) / 2);
    return [t.textContent.trim(), r.left >= 0 && r.right <= innerWidth && !!hit && t.contains(hit)];
})`);
// The Health page opens with the run at a glance, and its Nodes tile
// opens the Nodes page.
await evaluate(`location.hash = '#/health'`);
await sleep(1500);
const overview = await evaluate(`(() => {
    const tiles = [...document.querySelectorAll('.hl-overview .hl-tile')].map(t => t.querySelector('.hl-tile-label').textContent);
    const nodes = document.querySelector('.hl-overview .hl-tile-link');
    if (nodes) nodes.click();
    return { tiles, opened: location.hash };
})()`);
const widths = {};
for (const view of ['health', 'nodes', 'graph', 'launch-tree', 'entities', 'chains', 'diagnostics']) {
    await evaluate(`location.hash = '#/${view}'`);
    await sleep(1500);
    widths[view] = await evaluate('[document.documentElement.scrollWidth, innerWidth]');
}
console.log(JSON.stringify({ elements, errors, phone, history, widths, tabs, overview }));
ws.close();
stop(0);
