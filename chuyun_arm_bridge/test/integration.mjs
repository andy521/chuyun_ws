import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import express from '/root/ros2_web/node_modules/express/index.js';
import { registerArmPoseRoutes } from '/root/ros2_web/arm_pose_route.js';

assert.equal(process.env.ROS_DOMAIN_ID, '89', 'Use isolated ROS_DOMAIN_ID=89');
const [bridgeExe, mockExe] = process.argv.slice(2);
assert.ok(bridgeExe && mockExe, 'Pass bridge and mock executable paths');
const children = [];
function launch(exe, args = []) {
    const child = spawn(exe, args, { stdio: 'inherit' });
    children.push(child);
    return child;
}
async function stop(child) {
    if (child.exitCode !== null || child.signalCode !== null) return;
    const exited = once(child, 'exit');
    child.kill('SIGTERM');
    const timer = setTimeout(() => child.kill('SIGKILL'), 4000);
    try { await exited; } finally { clearTimeout(timer); }
}
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
async function waitFor(check, timeout = 10000) {
    const until = performance.now() + timeout;
    while (performance.now() < until) {
        try { if (await check()) return; } catch {}
        await sleep(50);
    }
    throw new Error('Timed out waiting for readiness');
}
const pose = { x: 0.16, y: 0, z: 0.12, pitch_deg: 0 };
async function request(path, body, base = 'http://127.0.0.1:13000/api/arm') {
    const response = await fetch(`${base}/${path}`, {
        ...(body === undefined ? {} : {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body)
        }),
        signal: AbortSignal.timeout(5000)
    });
    return { status: response.status, body: await response.json() };
}
const app = express();
app.use(express.json());
registerArmPoseRoutes(app, () => ({
    services: { set_arm_pose: '/arm_bridge_test/set_arm_pose' }
}), 'http://127.0.0.1:18082');
const server = app.listen(13000, '127.0.0.1');
await once(server, 'listening');
let bridge;
let mock;
try {
    bridge = launch(bridgeExe, ['--ros-args',
        '-p', 'service_name:=/arm_bridge_test/set_arm_pose',
        '-p', 'http_port:=18082']);
    await waitFor(async () => (await request('health')).status === 200);
    assert.equal((await request('pose', pose)).status, 503);
    mock = launch(mockExe);
    await waitFor(async () => (await request('health')).body.ready);
    const invalid = [{}, [], { ...pose, x: null }, { ...pose, x: true },
        { ...pose, x: '' }, { ...pose, x: 1e100 }];
    for (const body of invalid) {
        assert.equal((await request('pose', body)).status, 400);
        assert.equal((await request('pose', body, 'http://127.0.0.1:18082')).status, 400);
    }
    assert.equal((await request('pose', { ...pose, service: '/wrong' },
        'http://127.0.0.1:18082')).status, 409);
    const timings = [];
    for (let i = 0; i < 20; i++) {
        const started = performance.now();
        const response = await request('pose', pose);
        timings.push(performance.now() - started);
        assert.equal(response.status, 200);
        assert.equal(response.body.accepted, true);
        assert.ok(Math.abs(response.body.response.x - pose.x) < 1e-6);
    }
    assert.equal((await request('pose', { ...pose, x: -1 })).status, 422);
    const first = request('pose', { ...pose, x: 7 });
    await waitFor(async () => (await request('health')).body.busy);
    assert.equal((await request('pose', pose)).status, 429);
    assert.equal((await first).status, 200);
    const timedOut = await request('pose', { ...pose, x: 8 });
    assert.equal(timedOut.status, 504);
    assert.equal(timedOut.body.execution_unknown, true);
    await sleep(450);
    assert.equal((await request('pose', pose)).status, 200);
    await stop(mock);
    await waitFor(async () => !(await request('health')).body.ready);
    assert.equal((await request('pose', pose)).status, 503);
    mock = launch(mockExe);
    await waitFor(async () => (await request('health')).body.ready);
    assert.equal((await request('pose', pose)).status, 200);
    await stop(bridge);
    assert.equal((await request('pose', pose)).status, 503);
    // Also verify graceful shutdown while a command is in flight.
    bridge = launch(bridgeExe, ['--ros-args',
        '-p', 'service_name:=/arm_bridge_test/set_arm_pose',
        '-p', 'http_port:=18082']);
    await waitFor(async () => (await request('health')).body.ready);
    const interrupted = request('pose', { ...pose, x: 8 });
    await waitFor(async () => (await request('health')).body.busy);
    await stop(bridge);
    assert.ok([503, 504].includes((await interrupted).status));
    timings.sort((a, b) => a - b);
    console.log('PASS: valid/invalid input, rejection, busy, timeout/late response, ' +
        'controller reconnect, bridge unavailable, graceful shutdown');
    console.log(`20 mock calls: median ${((timings[9] + timings[10]) / 2).toFixed(2)} ms, ` +
        `max ${timings.at(-1).toFixed(2)} ms`);
} finally {
    for (const child of children) await stop(child);
    server.closeAllConnections();
    await new Promise(resolve => server.close(resolve));
}
