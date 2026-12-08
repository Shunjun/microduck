// End-to-end IPC against explicitly fake IO. Requires `cargo build -p robotd` first.
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { mkdtemp, readFile, writeFile, readdir, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import net from 'node:net';
import { fileURLToPath } from 'node:url';
import { setTimeout as pause } from 'node:timers/promises';

const binary = fileURLToPath(new URL('../../target/debug/robotd', import.meta.url));
const work = await mkdtemp(join(tmpdir(), 'duck-wizard-'));
const params = join(work, 'robotd.toml'), calibration = join(work, 'calibration.json'), socketPath = join(work, 'robotd.sock');
let child, socket, log = '', sequence = 0, buffer = '';
const pending = new Map();

function call(method, params = {}) {
  return new Promise((resolve, reject) => {
    const id = ++sequence;
    const timeout = setTimeout(() => { pending.delete(id); reject(Error(method + ' timed out')); }, 12000);
    pending.set(id, { resolve, reject, timeout });
    socket.write(JSON.stringify({ jsonrpc: '2.0', id, method, params }) + '\n');
  });
}
function data(chunk) {
  buffer += chunk.toString();
  for (let newline; (newline = buffer.indexOf('\n')) !== -1;) {
    const line = buffer.slice(0, newline); buffer = buffer.slice(newline + 1);
    if (!line) continue;
    const reply = JSON.parse(line), task = pending.get(reply.id);
    if (!task) continue;
    pending.delete(reply.id); clearTimeout(task.timeout);
    if (reply.error) task.reject(Error(reply.error.message)); else task.resolve(reply.result);
  }
}
async function until(check, message) {
  const deadline = Date.now() + 12000;
  while (Date.now() < deadline) { if (await check()) return; await pause(50); }
  throw Error(message);
}
async function stop() {
  socket?.destroy(); socket = undefined;
  if (child && child.exitCode === null) {
    const exited = once(child, 'exit'); child.kill('SIGTERM');
    const timeout = setTimeout(() => child.kill('SIGKILL'), 5000);
    try { await exited; } finally { clearTimeout(timeout); }
  }
  child = undefined; buffer = '';
}
async function start(extra = []) {
  log = '';
  child = spawn(binary, ['--fake', '--no-policy', '--params', params, '--socket', socketPath, '--servo-calibration', calibration, ...extra], { cwd: resolve(fileURLToPath(new URL('../..', import.meta.url))) });
  child.stdout.on('data', b => { log += b; }); child.stderr.on('data', b => { log += b; });
  await until(async () => {
    if (child.exitCode !== null) throw Error('fake robotd exited: ' + log);
    const connection = net.createConnection(socketPath);
    try { await once(connection, 'connect'); socket = connection; return true; }
    catch { connection.destroy(); return false; }
  }, 'fake IPC socket never appeared');
  socket.on('data', data);
  await call('hello', { api_version: 94, client: 'studio-commissioning-test' });
}
function ctl(args) {
  const r = spawnSync(fileURLToPath(new URL('../../target/debug/robotctl', import.meta.url)), ['--robot-socket', socketPath, ...args], { encoding:'utf8', timeout:15000 });
  assert.equal(r.status, 0, r.stderr || String(r.error));
  return JSON.parse(r.stdout);
}
const debug = (op, fields = {}) => call('robot.servoDebug', { op, ...fields });

try {
  await writeFile(params, '[bus]\ndriver="feetech1910"\nport="/dev/ttyS0"\n[policy]\nenabled=false\ngain=180\n[safety]\ngain_limp=40\n[audio]\nenabled=false\n');
  await start();
  assert.equal((await call('robot.hardware')).calibration_required, true);
  assert.equal(ctl(['debug','status','--json']).active, false);
  assert.equal(ctl(['debug','enter','--yes','--json']).active, true);
  assert.equal((await debug('status')).active, true, 'CLI and Studio IPC share the session');
  assert.equal(ctl(['robot','debug','exit','--yes','--json']).active, false);
  const before = await readFile(params, 'utf8');
  await assert.rejects(call('robot.setHardware', { servo_driver: 'feetech1910', port: '/dev/ttyS2', normal_p: 255 }), /P/);
  assert.equal(await readFile(params, 'utf8'), before, 'invalid combined settings must not partially save the port');
  await call('robot.setHardware', { servo_driver: 'feetech1910', port: '/dev/ttyS2', normal_p: 8, limp_p: 4 });
  await until(async () => (await call('robot.hardware')).effective_port === '/dev/ttyS2', 'new port was not adopted');
  await until(async () => { try { await debug('enter'); return true; } catch { return false; } }, 'debug unavailable after port change');
  const scan = await debug('scan');
  assert.equal(scan.readings.filter(r => !r.error && r.ticks != null).length, 15);
  // Preparation opens headroom without inventing a model zero or moving the joint.
  await debug('simulate_position', { id: 13, ticks: 4080 });
  const prepared = await debug('reference_prepare');
  assert.equal(prepared.readings.find(r => r.id === 13).ticks, 2048);
  assert.equal(prepared.reference_ticks, null);
  assert.equal(prepared.calibration_temporary, true);
  assert.ok(prepared.settings.every(j => j.zero_ticks == null && j.direction == null));
  await debug('simulate_position', { id: 13, ticks: 2248 });
  let repeated = await debug('reference_prepare');
  assert.equal(repeated.readings.find(r => r.id === 13).ticks, 2048, 'explicit re-entry resets all temporary midpoints');
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  await debug('exit');
  const cancelled = await debug('status');
  assert.equal(cancelled.calibration_checkpoint, true);
  assert.equal(cancelled.active, false);
  assert.equal(cancelled.reference_prepared, false);
  assert.equal(cancelled.reference_ticks, null);
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  await debug('enter');
  repeated = await debug('reference_prepare');
  // Reopening a bus must cancel its volatile transaction without committing a file.
  await call('robot.setHardware', { servo_driver: 'feetech1910', port: '/dev/ttyS4' });
  await until(async () => (await call('robot.hardware')).effective_port === '/dev/ttyS4', 'temporary calibration did not release the old port');
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  await call('robot.setHardware', { servo_driver: 'feetech1910', port: '/dev/ttyS2' });
  await until(async () => (await call('robot.hardware')).effective_port === '/dev/ttyS2', 'port did not return');
  await until(async () => { try { await debug('enter'); return true; } catch { return false; } }, 'debug unavailable after draft cancellation');
  repeated = await debug('reference_prepare');
  // Staging must not unload or change the live coordinate system; explicit preview has its own goal.
  await pause(2200);
  await debug('reference_capture');
  await assert.rejects(debug('mode', {mode:'hold',p:6}), /unknown field|invalid/i);
  await debug('mode', {mode:'hold'});
  const supported = await debug('scan');
  const reference21 = supported.reference_ticks[1];
  const staged = await debug('joint_calibration', {id:21,direction:1,min_ticks:reference21-200,max_ticks:reference21+200,mirror:true});
  assert.equal(staged.mode,'hold');
  assert.deepEqual(staged.settings.map(j=>j.offset_ticks),supported.settings.map(j=>j.offset_ticks));
  const afterStage = await debug('scan');
  assert.ok(afterStage.readings.every(r=>r.torque===true));
  assert.deepEqual(afterStage.readings.map(r=>r.ticks),supported.readings.map(r=>r.ticks));
  const reference20=supported.reference_ticks[0];
  await debug('joint_calibration',{id:20,direction:1,min_ticks:reference20-200,max_ticks:reference20+200,mirror:false});
  await assert.rejects(debug('gain',{id:20,p:33}), /unknown variant|invalid/i);
  const held20=await debug('joint_mode',{id:20,mode:'hold'});
  assert.equal(held20.readings.find(r=>r.id===20).p,8,'holding uses the configured global normal gain');
  assert.equal(held20.readings.find(r=>r.id===21).p,8,'holding uses the configured global normal gain');
  const capped20=await debug('output_limit',{id:20,limit:350});
  assert.equal(capped20.joint_states.find(j=>j.id===20).output_ceiling,350);
  assert.equal(capped20.readings.find(r=>r.id===20).output_limit,350);
  await debug('move_to_limit',{id:21,ticks:reference21+120,min_ticks:reference21-200,max_ticks:reference21+200});
  const concurrent=await debug('move_to_limit',{id:20,ticks:reference20+96,min_ticks:reference20-200,max_ticks:reference20+200});
  // Fake IO can reach the exact goal before the next IPC reply is sampled.
  // Both active movement and the resulting hold are valid; final positions are checked below.
  assert.ok(['moving','hold'].includes(concurrent.joint_states.find(j=>j.id===20).mode));
  assert.ok(['moving','hold'].includes(concurrent.joint_states.find(j=>j.id===21).mode));
  assert.equal(concurrent.joint_states.find(j=>j.id===22).mode,'hold');
  const partlyOff=await debug('joint_mode',{id:22,mode:'off'});
  assert.equal(partlyOff.joint_states.find(j=>j.id===22).mode,'off');
  assert.ok(['moving','hold'].includes(partlyOff.joint_states.find(j=>j.id===20).mode));
  await until(async()=>!(await debug('status')).moving,'concurrent explicit previews never completed');
  const afterMove = await debug('scan');
  assert.equal(afterMove.readings.find(r=>r.id===21).ticks,reference21+120);
  assert.equal(afterMove.readings.find(r=>r.id===20).ticks,reference20+96);
  assert.deepEqual(afterMove.readings.filter(r=>![20,21].includes(r.id)).map(r=>r.ticks),supported.readings.filter(r=>![20,21].includes(r.id)).map(r=>r.ticks));
  assert.equal(afterMove.joint_states.find(j=>j.id===20).mode,'hold');
  assert.equal(afterMove.joint_states.find(j=>j.id===21).mode,'hold');
  assert.equal(afterMove.mode,'hold');
  await debug('mode',{mode:'off'});
  repeated = await debug('reference_prepare');
  // Restore this simulator joint to its standard-pose coordinate for the capture fixture.
  await debug('simulate_position', { id: 13, ticks: scan.readings.find(r => r.id === 13).ticks });
  await pause(2200);
  await debug('reference_capture');
  // Leave headroom for the later midpoint adjustment: shifting a full 0..4095
  // interval would create invalid EEPROM endpoints. Simulator fixture only.
  await debug('settings', { joints: repeated.settings.map(j => ({ ...j, direction: 1, min_ticks: 500, max_ticks: 3500 })) });
  await assert.rejects(debug('finish'), /calibration|missing|invalid|field/i);
  // Stationary capture deliberately needs a real sampling window, rather than synthetic timestamps.
  await pause(2200);
  await debug('capture'); await debug('save');
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  const pose = { joints: (await debug('status')).settings };
  const beforeZero = (await debug('scan')).readings.find(r => r.id === 13);
  await debug('set_zero', { id: 13, ticks: 2100 });
  const adjusted = { joints: (await debug('status')).settings };
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  assert.deepEqual(adjusted.joints.filter(j => j.id !== 13), pose.joints.filter(j => j.id !== 13));
  const joint = adjusted.joints.find(j => j.id === 13);
  const previous = pose.joints.find(j => j.id === 13);
  const shift = 2048 - 2100;
  const expectedOffset = ((beforeZero.offset_ticks - shift + 2048) % 4096 + 4096) % 4096 - 2048;
  assert.equal(joint.zero_ticks, 2048, 'model zero is normalized to the hardware midpoint');
  assert.equal(joint.offset_ticks, expectedOffset, 'requested zero is represented by the hardware offset');
  assert.equal(joint.min_ticks, previous.min_ticks + shift);
  assert.equal(joint.max_ticks, previous.max_ticks + shift);
  const afterZero = (await debug('scan')).readings.find(r => r.id === 13);
  assert.equal(afterZero.offset_ticks, joint.offset_ticks, 'saved offset must match live readback');
  assert.equal(afterZero.torque, false, 'zero edits must leave the joint unloaded');
  assert.equal(afterZero.ticks - 2048, beforeZero.ticks - 2100, 'normalization must preserve the requested physical angle');
  assert.equal((await readdir(work)).some(name => name.endsWith('.bak')), false, 'temporary saves must not create file backups');
  await debug('units', { speed_rad_s_per_unit: .01, current_ma_per_unit: .1 }); // Simulator values only.
  const checkpointState = await debug('status');
  await stop(); await start();
  const resumed = await debug('status');
  assert.equal(resumed.calibration_checkpoint, true);
  assert.equal(resumed.active, false);
  assert.equal(resumed.mode, 'off');
  assert.deepEqual(resumed.settings, checkpointState.settings, 'saved per-step progress survives robotd restart');
  await debug('enter');
  assert.equal((await debug('status')).mode, 'off', 'resuming must not enable follow');
  assert.ok((await debug('scan')).readings.every(r => r.torque === false));
  await pause(2200);
  await debug('imu_capture', { mount: [1, 0, 0, 0] }); await debug('imu_save');
  await assert.rejects(readFile(calibration), { code: 'ENOENT' });
  const finished = await debug('finish');
  assert.equal(finished.calibration_required, false);
  assert.equal(finished.calibration_temporary, false);
  assert.equal(finished.calibration_checkpoint, false);
  assert.ok(!(await readdir(work)).some(name => name.endsWith('.commissioning.json')));
  await until(async () => !(await call('robot.hardware')).calibration_required, 'normal state did not resume');
  const committed = JSON.parse(await readFile(calibration, 'utf8'));
  assert.equal(committed.commissioning_pending, undefined);
  assert.equal(committed.servo_calibration_storage, 'device-v1');
  assert.equal(committed.initialized, true);
  assert.equal(committed.servo_driver, 'feetech1910');
  assert.equal(committed.servo_identity.length, 15);
  assert.deepEqual(committed.joints, adjusted.joints.map(({ id, direction }) => ({ id, direction })),
    'completed host metadata must not retain encoder zero, offset or limits');
  assert.equal(committed.commissioning_reference_ticks, undefined);
  await stop(); await start();
  assert.equal((await call('robot.hardware')).calibration_required, false, 'completed calibration survives restart');
  await stop();

  await start(['--port', '/dev/ttyS7']);
  const overridden = await call('robot.hardware');
  assert.equal(overridden.configured_port, '/dev/ttyS2');
  assert.equal(overridden.effective_port, '/dev/ttyS7');
  assert.equal(overridden.port_override, true);
  const locked = await readFile(params, 'utf8');
  await assert.rejects(call('robot.setHardware', { servo_driver: 'feetech1910', port: '/dev/ttyS0' }), /--port|override/i);
  assert.equal(await readFile(params, 'utf8'), locked);
  await call('robot.setHardware', { servo_driver: 'feetech1910', normal_p: 6 });
  assert.equal((await call('robot.hardware')).normal_p, 6, 'CLI port override must not lock gain editing');
  await stop();
  // A fresh device uses candidate previews, then one independent all-joint zero commit.
  await rm(calibration, { force: true });
  await start();
  ctl(['debug','enter','--yes','--json']);
  const editor = ctl(['debug','zero-prepare','--yes','--json']);
  assert.equal(editor.zero_offset_editor.length, 15);
  assert.equal(editor.mode, 'hold');
  const anchor = editor.zero_offset_editor[0];
  const hardwareOffsets = editor.readings.map(r => r.offset_ticks);
  for (let n = 0; n < 2; n++) {
    ctl(['debug','zero-preview','--id', String(anchor.id), '--offset',String(anchor.initial_offset+1),'--yes','--json']);
    await until(async () => !(await debug('status')).moving, 'zero preview did not finish');
    const current = await debug('scan');
    assert.equal(current.readings[0].ticks, anchor.start_ticks+1);
    assert.deepEqual(current.readings.map(r=>r.offset_ticks),hardwareOffsets);
  }
  await assert.rejects(debug('mode',{mode:'follow'}), /unknown variant|invalid/);
  await pause(2200);
  const savedZero = ctl(['debug','zero-save','--yes','--json']);
  assert.deepEqual(savedZero.reference_ticks, Array(15).fill(2048));
  assert.ok(savedZero.readings.every(r=>r.torque===true));
  assert.equal(savedZero.readings[0].offset_ticks,anchor.initial_offset+1);
  assert.equal(savedZero.zero_offset_editor,null);
  await debug('joint_return_zero',{id:anchor.id});
  await until(async () => !(await debug('status')).moving, 'staged zero return did not finish');
  assert.equal((await debug('scan')).readings[0].ticks,2048);
  await debug('exit');
  await stop(); await start();
  const zeroRestored = await debug('status');
  assert.deepEqual(zeroRestored.reference_ticks,Array(15).fill(2048));
  assert.equal(zeroRestored.active,false);
  const resumedZero = await debug('enter');
  assert.equal(resumedZero.readings[0].offset_ticks, anchor.initial_offset+1);
  assert.ok(resumedZero.readings.every(r=>r.torque===false));
  console.log('PASS: fake commissioning, atomic hardware edit, safe port handover, individual zero, independent IMU/units, reboot persistence, explicit finish, CLI override, immutable zero previews and RAM-only zero staging and re-entry.');
} catch (error) {
  console.error(log.slice(-4000)); throw error;
} finally {
  await stop();
  for (const task of pending.values()) { clearTimeout(task.timeout); task.reject(Error('test stopped')); }
  await rm(work, { recursive: true, force: true });
}
