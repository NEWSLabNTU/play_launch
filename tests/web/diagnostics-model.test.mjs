// The Diagnostics page's order: what needs attention first.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { orderDiagnostics } from '../../src/play_launch/src/web/assets/js/components/diagnostics-model.js';

const row = (name, level) => ({ hardware_id: 'hw', name, level, message: '', timestamp: '2026-12-19T00:00:00Z' });
const rows = [row('b ok', 'Ok'), row('a stale', 'Stale'), row('c error', 'Error'), row('d warn', 'Warning'),
    row('a error', 'ERROR'), row('a ok', 'OK')];

test('errors first, then warnings, then stale, then OK; ties by name', () => {
    assert.deepEqual(orderDiagnostics(rows).map(d => d.name),
        ['a error', 'c error', 'd warn', 'a stale', 'a ok', 'b ok']);
});

test('ascending puts OK first, ties still by name', () => {
    assert.deepEqual(orderDiagnostics(rows, { sortDir: 'asc' }).map(d => d.name),
        ['a ok', 'b ok', 'a stale', 'd warn', 'a error', 'c error']);
});

test('a level filter keeps that level and every one above it', () => {
    assert.deepEqual(orderDiagnostics(rows, { levelFilter: 'WARNING' }).map(d => d.name),
        ['a error', 'c error', 'd warn']);
    assert.deepEqual(orderDiagnostics(rows, { levelFilter: 'ERROR' }).map(d => d.name), ['a error', 'c error']);
});
