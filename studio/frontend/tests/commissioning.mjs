import test from 'node:test'
import assert from 'node:assert/strict'
import { servoResponseCount, referenceOffsetDegrees, observedDirection, demoPose, demoDegrees, saveAndVerifyPort, debugModeRequest } from '../src/lib/commissioning.ts'

test('numeric debug P validates before enabling while unload ignores an unfinished P draft', () => {
  assert.deepEqual(debugModeRequest('follow', '8', 20), { mode: 'follow', p: 8 })
  assert.deepEqual(debugModeRequest('off', '', 6), { mode: 'off', p: 6 })
  assert.deepEqual(debugModeRequest('off', '999', 6), { mode: 'off', p: 6 })
  for (const p of ['', ' ', '-1', '255', '1.5', 'NaN'])
    assert.throws(() => debugModeRequest('hold', p, 20), /0.*254/)
})

test('one action saves hardware, waits for reconnect, then probes and returns only the servo count', async () => {
  const calls = []
  let reads = 0
  const result = await saveAndVerifyPort({
    save: async () => { calls.push('save') },
    hardware: async () => { calls.push('hardware'); return { bus_status: ++reads === 1 ? 'reconfiguring' : 'waiting', restart_required: false } },
    wait: async () => { calls.push('wait') },
    probe: async () => { calls.push('probe'); return { readings: [{ ticks: 12, error: null }, { ticks: null, error: 'timeout' }] } },
  })
  assert.equal(result.count, 1)
  assert.deepEqual(calls, ['save', 'hardware', 'wait', 'hardware', 'probe'])
})
test('failed save, pending restart and zero responding servos never verify a port', async () => {
  let probes = 0
  const input = {
    save: async () => {}, hardware: async () => ({ restart_required: false, bus_status: 'ready' }),
    probe: async () => { probes++; return { readings: [] } }, wait: async () => {},
  }
  await assert.rejects(saveAndVerifyPort({ ...input, save: async () => { throw Error('save failed') } }), /save failed/)
  await assert.rejects(saveAndVerifyPort({ ...input, hardware: async () => ({ restart_required: true }) }), /重启/)
  assert.equal(probes, 0)
  await assert.rejects(saveAndVerifyPort(input), /没有读到有效舵机/)
  await assert.rejects(saveAndVerifyPort({ ...input, hardware: async () => ({ bus_status: 'reconfiguring' }) }), /重连/)
  assert.equal(probes, 1)
})

test('serial validation accepts a servo response without requiring normal policy readiness or all 15 servos', () => {
  assert.equal(servoResponseCount({ readings: [{ id: 20, ticks: 0, error: null }] }), 1)
  assert.equal(servoResponseCount({ readings: [{ id: 20, ticks: null, error: 'timeout' }] }), 0)
  assert.equal(servoResponseCount({ readings: [{ id: 20, ticks: 10, error: 'fault' }] }), 0)
  assert.equal(servoResponseCount(null), 0)
})
test('direction accepts either safe side without requiring ten degrees and rejects noise or conflicting evidence', () => {
  assert.equal(observedDirection(2000, 2114, 1886), 1)
  assert.equal(observedDirection(2000, 1886, 2114), -1)
  assert.equal(observedDirection(2000, 2008, undefined), 1)
  assert.equal(observedDirection(2000, undefined, 1992), 1)
  assert.equal(observedDirection(2000, undefined, 2008), -1)
  assert.equal(observedDirection(0, 8, undefined), 1)
  assert.equal(observedDirection(32767, undefined, 32759), 1)
  for (const points of [[2114, 2130], [2001, 1999], [2007, undefined], [undefined, undefined], [NaN, undefined]])
    assert.equal(observedDirection(2000, ...points), null)
})
test('direction uses the captured start even when both samples are on the same side of zero', () => {
  assert.equal(observedDirection(2100, 2092, undefined), -1)
  assert.equal(observedDirection(1900, 1908, undefined), 1)
})
test('angle annotation is relative to the saved pose and does not guess a missing direction', () => {
  assert.equal(referenceOffsetDegrees(2050, 1026, -1), -90)
  assert.equal(referenceOffsetDegrees(-68, -68, 1), 0)
  assert.equal(referenceOffsetDegrees(100, 0, null), null)
  assert.equal(referenceOffsetDegrees(null, 0, 1), null)
})
test('model demonstration changes only the selected virtual joint and leaves the source pose intact', () => {
  const reference = Array(15).fill(.2)
  const pose = demoPose(reference, 3, 1)
  assert.ok(Math.abs(pose[3] - .2 - Math.PI / 18) < 1e-9)
  assert.equal(pose[2], .2)
  assert.equal(reference[3], .2)
  assert.equal(demoDegrees(9), 5)
})

test('guided calibration visits mouth to neck and one leg; the display retains both legs', async () => {
  const { jointDisplayOrder, guidedJointOrder, labels, nextGuidedJoint } = await import('../src/lib/motion.ts')
  assert.deepEqual(jointDisplayOrder.map(i => labels[i]), [
    '嘴部', '头部侧摆', '头部偏航', '头部俯仰', '颈部俯仰',
    '左髋偏航', '左髋侧摆', '左髋俯仰', '左膝', '左踝',
    '右髋偏航', '右髋侧摆', '右髋俯仰', '右膝', '右踝',
  ])
  assert.equal(new Set(jointDisplayOrder).size, 15)
  assert.deepEqual(guidedJointOrder, [9, 8, 7, 6, 5, 0, 1, 2, 3, 4])
  assert.deepEqual(guidedJointOrder.slice(1), guidedJointOrder.slice(0, -1).map(nextGuidedJoint))
  assert.equal(nextGuidedJoint(4), null)
  assert.equal(nextGuidedJoint(10), null)
  assert.equal(nextGuidedJoint(14), null)
  assert.equal(nextGuidedJoint(-1), null)
})

test('safe limits include the standard pose without depending on old direction samples', async () => {
  const { validGuidedEndpoints } = await import('../src/lib/commissioning.ts')
  assert.equal(validGuidedEndpoints(1864, 2187, 2048), true)
  assert.equal(validGuidedEndpoints(2187, 1864, 2048), true)
  assert.equal(validGuidedEndpoints(1864, 2187, 1864), true)
  assert.equal(validGuidedEndpoints(2048, 2048, 2048), false)
  assert.equal(validGuidedEndpoints(1864, 2000, 2048), false)
  assert.equal(validGuidedEndpoints(undefined, 2187, 2048), false)
  assert.equal(validGuidedEndpoints(-32768, 2187, 2048), false)
})

test('reference step centers before follow and advances only after all operations succeed', async () => {
  const { startReferenceStep } = await import('../src/lib/commissioning.ts')
  for (const failure of ['enter', 'prepare', 'follow', null]) {
    const calls = []
    const actions = {
      enter: async () => { calls.push('enter'); if (failure === 'enter') throw Error('enter failed') },
      prepare: async () => { calls.push('prepare'); if (failure === 'prepare') throw Error('prepare failed') },
      follow: async () => { calls.push('follow'); if (failure === 'follow') throw Error('follow failed') },
      advance: () => calls.push('advance'),
    }
    if (failure) {
      await assert.rejects(startReferenceStep(actions), /failed/)
      assert.equal(calls.includes('advance'), false)
    } else {
      await startReferenceStep(actions)
      assert.deepEqual(calls, ['enter', 'prepare', 'follow', 'advance'])
    }
  }
  const calls = []
  await startReferenceStep({ prepare: async () => calls.push('prepare'), follow: async () => calls.push('follow'), advance: () => calls.push('advance') })
  assert.deepEqual(calls, ['prepare', 'follow', 'advance'])
})

test('debug session switch exits the session rather than merely unloading', async () => {
  const { setDebugEnabled } = await import('../src/lib/commissioning.ts')
  const calls = []
  const run = async (op, fields) => { calls.push([op, fields]) }
  await setDebugEnabled(false, true, 20, { run })
  assert.deepEqual(calls.map(c => c[0]), ['exit'])
  calls.length = 0
  await setDebugEnabled(true, true, 20, { run, started: () => calls.push(['started']) })
  assert.deepEqual(calls.map(c => c[0]), ['enter', 'started'])
  calls.length = 0
  await setDebugEnabled(true, true, 20, { run: async op => calls.push(op) })
  assert.deepEqual(calls, ['enter'])
})
test('resume comes from the robot temporary draft, not a previous browser step', async () => {
  const { resumeCalibrationStep } = await import('../src/lib/commissioning.ts')
  const state = { active: true, calibration_temporary: true, calibration_checkpoint: true, reference_ticks: null, joint_calibrated: Array(15).fill(false), imu_mount: null, imu_candidate: null }
  assert.equal(resumeCalibrationStep(state), 1)
  assert.equal(resumeCalibrationStep({...state, reference_ticks:Array(15).fill(2048)}), 2)
  assert.equal(resumeCalibrationStep({...state, reference_ticks:Array(15).fill(2048), joint_calibrated:Array(15).fill(true)}), 3)
  assert.equal(resumeCalibrationStep({...state, reference_ticks:Array(15).fill(2048), joint_calibrated:Array(15).fill(true), imu_mount:[1,0,0,0]}), 4)
  assert.equal(resumeCalibrationStep({...state, active:false}), 1)
  assert.equal(resumeCalibrationStep({...state, active:false, reference_ticks:Array(15).fill(2048), joint_calibrated:Array(15).fill(true), imu_mount:[1,0,0,0]}), 4)
  assert.equal(resumeCalibrationStep({...state, reference_ticks:Array(15).fill(2048), joint_calibrated:Array(15).fill(true), imu_mount:[1,0,0,0], imu_calibration:{upright:true,forward:false,left:false,complete:false}}), 3)
  assert.equal(resumeCalibrationStep({...state, imu_mount:[1,0,0,0]}), 1)
  assert.equal(resumeCalibrationStep(state, false), 0)
  assert.equal(resumeCalibrationStep({...state, calibration_temporary:false}), 1)
})


test('one-button direction sampling preserves saved direction and defaults unset directions forward', async () => {
  const { configuredDirection, directionDemoSign, beginDirectionCalibration, confirmDirectionCalibration } = await import('../src/lib/commissioning.ts')
  assert.equal(configuredDirection(undefined), 1)
  assert.equal(configuredDirection(null), 1)
  assert.equal(configuredDirection(-1), -1)
  assert.equal(configuredDirection(1), 1)
  for (let i = 0; i < 5; i++) assert.equal(directionDemoSign(i), -directionDemoSign(i + 10))
  const left = beginDirectionCalibration(20, 2100, 0)
  assert.equal(confirmDirectionCalibration(left, 20, 2108), 1)
  assert.equal(confirmDirectionCalibration(left, 20, 2092), -1)
  const right = beginDirectionCalibration(10, 2100, 10)
  assert.equal(confirmDirectionCalibration(right, 10, 2092), 1)
  assert.throws(() => confirmDirectionCalibration(left, 21, 2108), /重新校准/)
  assert.throws(() => confirmDirectionCalibration(left, 20, 2107), /8/)
  assert.throws(() => beginDirectionCalibration(20, NaN, 0), /读数/)
})

test('preset endpoints use model coordinates, reference pose and installation direction', async () => {
  const { presetAngles, ticksForAngle, angleForTicks, captureLimit } = await import('../src/lib/joint-limits.ts')
  assert.deepEqual(presetAngles(0), [-25, 30])
  assert.deepEqual(presetAngles(10), [-30, 25])
  assert.deepEqual(presetAngles(9), [-5, 30])
  for (const direction of [1, -1]) {
    const ticks = ticksForAngle(-20, 2048, 20, direction)
    assert.ok(Math.abs(angleForTicks(ticks, 2048, 20, direction) + 20) < .05)
    assert.deepEqual(captureLimit([-25, 30], -18), [-18, 30])
    assert.deepEqual(captureLimit([-25, 30], 22), [-25, 22])
  }
  assert.deepEqual(captureLimit([-90, 60], 10, 20), [10, 60])
  assert.deepEqual(captureLimit([-90, 60], 30, 20), [-90, 30])
  assert.throws(() => captureLimit([-90, 60], 20, 20), /零位/)
  assert.throws(() => captureLimit([-25, 30], 0), /零位/)
  assert.throws(() => captureLimit([-25, 30], NaN), /读数/)
  assert.deepEqual(presetAngles(0), [-25, 30], 'reset presets must not be mutated by another joint')
})

test('UI preset angles stay aligned with the checked-in simulation kinematics', async () => {
  const { readFile } = await import('node:fs/promises')
  const { presetAngles } = await import('../src/lib/joint-limits.ts')
  const xml = await readFile(new URL('../../../kinematics/assets/alpha/robot_walk.xml', import.meta.url), 'utf8')
  const names = ['left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle','neck_pitch','head_pitch','head_yaw','head_roll',null,'right_hip_yaw','right_hip_roll','right_hip_pitch','right_knee','right_ankle']
  for (let i=0; i<names.length; i++) {
    if (!names[i]) continue
    const joint = [...xml.matchAll(/<joint\b[^>]*>/g)].find(m => m[0].includes(`name="${names[i]}"`))?.[0]
    const range = /range="([^"]+)"/.exec(joint)?.[1].split(/\s+/).map(Number)
    assert.ok(range, names[i])
    range.forEach((r,j) => assert.ok(Math.abs(r*180/Math.PI-presetAngles(i)[j]) < .001, names[i]))
  }
})

test('reopening XL330 commissioning skips zero preparation', async () => {
  const { setDebugEnabled } = await import('../src/lib/commissioning.ts')
  const calls = []
  await setDebugEnabled(true, true, 20, { prepareZero:false, run:async (op) => calls.push(op) })
  assert.deepEqual(calls, ['enter'])
})


test('pose capture maps upright, forward and left without supplying guessed mount axes', async () => {
  const { captureImuPose, levelSavedImu } = await import('../src/lib/commissioning.ts')
  const calls = []
  const run = async (op, fields) => { calls.push([op, fields]); return { imu_calibration:{ complete:op === 'imu_pose_capture' && fields.pose === 'left' } } }
  assert.equal((await captureImuPose(run, 'upright')).imu_calibration.complete, false)
  await captureImuPose(run, 'forward')
  assert.equal((await captureImuPose(run, 'left')).imu_calibration.complete, true)
  await levelSavedImu(run)
  assert.deepEqual(calls, [['imu_pose_capture',{pose:'upright'}], ['imu_pose_capture',{pose:'forward'}], ['imu_pose_capture',{pose:'left'}], ['imu_capture',undefined], ['imu_save',undefined]])
})


test('serial Next only probes while explicit Start prepares before following', async () => {
  const { startZeroCalibration, verifySerialStep } = await import('../src/lib/commissioning.ts')
  const calls = []
  const state = { active:false, p:12, readings:[{ticks:2048,error:null}], reference_ticks:null, joint_calibrated:Array(15).fill(false), imu_mount:[1,0,0,0], imu_candidate:null }
  const run = async (op, fields) => { calls.push([op,fields]); return state }
  assert.equal((await verifySerialStep(run)).step, 1)
  assert.deepEqual(calls, [['probe',undefined]])
  calls.length = 0
  await startZeroCalibration(run, state)
  assert.deepEqual(calls, [['enter',undefined],['reference_prepare',undefined],['mode',{mode:'follow',p:12}]])
  calls.length = 0
  await startZeroCalibration(run, {...state,active:true})
  assert.deepEqual(calls.map(c=>c[0]), ['reference_prepare','mode'])
  await assert.rejects(verifySerialStep(async () => ({...state,readings:[]})), /没有读到有效舵机/)
})


test('an unfinished IMU retake is incomplete even when an older saved mount exists', async () => {
  const { reusableImu } = await import('../src/lib/calibration.ts')
  const state = { imu_candidate:null, imu_mount:[1,0,0,0], imu_calibration:{upright:true,forward:false,left:false,complete:false} }
  assert.equal(reusableImu(state), false)
  assert.equal(reusableImu({...state,imu_calibration:{upright:true,forward:true,left:true,complete:true}}), true)
})

test('limit preview targets each angle before sorting negative-direction bounds', async () => {
  const { limitMoveRequest } = await import('../src/lib/commissioning.ts')
  const { ticksForAngle } = await import('../src/lib/joint-limits.ts')
  const state = { active:true, mode:'follow', moving:false, joint_states:[{id:20,mode:'follow',target_ticks:null}], readings:[{id:20,ticks:2048,error:null,torque:true}] }
  for (const sign of [1,-1]) {
    const targets = [-25,30].map(angle => ticksForAngle(angle,2048,0,sign))
    const endpoints = [...targets].sort((a,b)=>a-b)
    for (const [i,ticks] of targets.entries()) {
      const result = limitMoveRequest({state,fresh:true,id:20,ticks,endpoints,reference:2048,validEndpoints:true})
      assert.deepEqual(result, {id:20,ticks:targets[i],min_ticks:endpoints[0],max_ticks:endpoints[1]})
    }
    if (sign === -1) assert.equal(targets[0], endpoints[1])
  }
})

test('limit preview rejects disabled motion, stale or unhealthy readings and invalid targets', async () => {
  const { limitMoveRequest } = await import('../src/lib/commissioning.ts')
  const state = { active:true, mode:'hold', moving:false, joint_states:[{id:20,mode:'follow',target_ticks:null}], readings:[{id:20,ticks:2048,error:null,torque:true}] }
  const request = {state,fresh:true,id:20,ticks:2000,endpoints:[1800,2300],reference:2048,validEndpoints:true}
  for (const patch of [
    {state:{...state,active:false}}, {state:{...state,joint_states:[{id:20,mode:'off',target_ticks:null}]}}, {state:{...state,joint_states:[{id:20,mode:'unknown',target_ticks:null}]}},
    {state:{...state,joint_states:[{id:20,mode:'moving',target_ticks:2200}]}}, {fresh:false}, {state:{...state,readings:[]}},
    {state:{...state,readings:[{id:20,ticks:NaN,error:null}]}},
    {state:{...state,readings:[{id:20,ticks:2048,error:'timeout'}]}},
    {ticks:-1}, {ticks:4096}, {ticks:NaN}, {ticks:2000.5},
    {endpoints:[2300,1800]}, {endpoints:[1800,1900]}, {endpoints:[-1,4095]}, {endpoints:[0,4096]},
    {state:{...state,readings:[{id:20,ticks:2048,error:null,torque:false}]}},
    {validEndpoints:false},
  ]) assert.throws(() => limitMoveRequest({...request,...patch}))
  assert.equal(limitMoveRequest({...request,ticks:2400}).ticks,2400)
  assert.equal(limitMoveRequest({...request,state:{...state,readings:[{id:20,ticks:1700,error:null,torque:true}]}}).ticks,2000)
  assert.equal(limitMoveRequest({...request,ticks:0,endpoints:[0,4095]}).ticks,0)
  assert.equal(limitMoveRequest({...request,ticks:4095,endpoints:[0,4095]}).ticks,4095)
})


test('another moving joint and mixed batch context do not block the selected servo target', async () => {
  const { limitMoveRequest } = await import('../src/lib/commissioning.ts')
  const state = { active:true, mode:'off', moving:true,
    joint_states:[{id:20,mode:'hold',target_ticks:null},{id:21,mode:'moving',target_ticks:2300}],
    readings:[{id:20,ticks:2048,error:null,torque:true},{id:21,ticks:2100,error:null,torque:true}] }
  const request = {state,fresh:true,id:20,ticks:2000,endpoints:[1800,2300],reference:2048,validEndpoints:true}
  assert.equal(limitMoveRequest(request).id,20)
  assert.equal(limitMoveRequest({...request,state:{...state,joint_states:[{id:20,mode:'follow',target_ticks:null},state.joint_states[1]]}}).id,20)
  assert.throws(()=>limitMoveRequest({...request,id:21}), /移动完成/)
  assert.throws(()=>limitMoveRequest({...request,id:22}), /保持或跟随/)
})

test('batch mode selection reflects uniform actual joint modes and clears for mixed or moving', async () => {
  const { uniformJointMode } = await import('../src/lib/commissioning.ts')
  const states = mode => Array.from({length:15},(_,i)=>({id:i+1,mode,target_ticks:null}))
  for (const mode of ['off','hold','follow']) assert.equal(uniformJointMode(states(mode)),mode)
  assert.equal(uniformJointMode([{...states('follow')[0],mode:'hold'},...states('follow').slice(1)]),'')
  assert.equal(uniformJointMode(states('moving')),'')
  assert.equal(uniformJointMode([]),'')
  assert.equal(uniformJointMode(undefined),'')
})

test('batch P apply sends gain only and never changes or cancels individual modes', async () => {
  const { applyDebugGain } = await import('../src/lib/commissioning.ts')
  const calls = []
  await applyDebugGain(async (op,fields)=>calls.push([op,fields]), '23')
  assert.deepEqual(calls,[['gain',{id:null,p:23}]])
  for (const value of ['', '-1', '255', '1.2']) await assert.rejects(applyDebugGain(async ()=>{},value))
})


test('installation labels compare encoder mapping with the RL standard assembly', async () => {
  const { installationDirection, encoderDirection, standardEncoderDirection, beginDirectionCalibration, confirmDirectionCalibration } = await import('../src/lib/commissioning.ts')
  const measured = confirmDirectionCalibration(beginDirectionCalibration(32, 700, 7), 32, 300)
  assert.equal(measured, -1)
  assert.equal(installationDirection(measured, 'feetech1910', 32), 1)
  assert.equal(encoderDirection(1, 'feetech1910', 32), -1)
  assert.equal(encoderDirection(-1, 'feetech1910', 32), 1)
  assert.equal(installationDirection(1, 'feetech1910', 32), -1)
  assert.equal(installationDirection(null, 'feetech1910', 32), null)
  assert.equal(standardEncoderDirection('xl330', 32), 1)
  assert.equal(standardEncoderDirection('feetech1910', 31), -1)
  for (const driver of ['xl330', 'feetech1910']) {
    for (const id of [20,21,22,23,24,30,31,32,33,34,10,11,12,13,14]) {
      for (const mapping of [1, -1])
        assert.equal(encoderDirection(installationDirection(mapping, driver, id), driver, id), mapping)
    }
  }
})


test('all standard HD1910 calibration samples display normal installation', async () => {
  const { installationDirection, encoderDirection, standardEncoderDirection, directionDemoSign, beginDirectionCalibration, confirmDirectionCalibration } = await import('../src/lib/commissioning.ts')
  const ids = [20,21,22,23,24,30,31,32,33,34,10,11,12,13,14]
  for (const [index,id] of ids.entries()) {
    const baseline = id === 34 ? 1 : -1
    assert.equal(standardEncoderDirection('feetech1910', id), baseline)
    assert.equal(standardEncoderDirection('xl330', id), 1)
    const measured = confirmDirectionCalibration(beginDirectionCalibration(id, 2000, index), id,
      2000 + directionDemoSign(index) * baseline * 24)
    assert.equal(measured, baseline)
    assert.equal(installationDirection(measured, 'feetech1910', id), 1)
    assert.equal(installationDirection(-measured, 'feetech1910', id), -1)
    assert.equal(encoderDirection(1, 'feetech1910', id), baseline)
  }
})
