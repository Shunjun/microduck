import test from 'node:test'
import assert from 'node:assert/strict'
import { DEFAULT_VIEW, PITCH_LIMITS, clampPitch, draggedPitch, cameraUniforms, Preview } from '../src/lib/preview.js'

test('positive camera elevation sees roofs first and the floor recedes upwards', () => {
  const [, , cosine, sine] = cameraUniforms(0, DEFAULT_VIEW.pitch)
  // These are the shader height/depth equations with yaw=0, at the same screen x.
  const height = (y, z) => cosine * z - sine * y
  const depth = (y, z) => cosine * y + sine * z
  assert.ok(DEFAULT_VIEW.pitch > 0)
  assert.ok(depth(0, 0.2) < depth(0, 0), 'a roof must be closer than the floor')
  assert.ok(height(0.2, 0) > height(0, 0), 'far floor points rise towards the horizon')
  assert.ok(cameraUniforms(0, -0.2)[3] > 0, 'a negative elevation deliberately views from below')
})

test('drag limits are -30 to +70 degrees and reset uses the same default as startup', () => {
  assert.ok(Math.abs(PITCH_LIMITS.min * 180 / Math.PI + 30) < 1e-10)
  assert.ok(Math.abs(PITCH_LIMITS.max * 180 / Math.PI - 70) < 1e-10)
  assert.equal(clampPitch(-10), PITCH_LIMITS.min)
  assert.equal(clampPitch(10), PITCH_LIMITS.max)
  assert.equal(clampPitch(DEFAULT_VIEW.pitch), DEFAULT_VIEW.pitch)
  const orientation = [1, 0, 0, 0]
  const view = { yaw: 10, pitch: -3, zoom: 2, orientation, draw() {} }
  Preview.prototype.reset.call(view)
  assert.equal(view.yaw, DEFAULT_VIEW.yaw)
  assert.equal(view.pitch, DEFAULT_VIEW.pitch)
  assert.equal(view.zoom, DEFAULT_VIEW.zoom)
  assert.equal(view.orientation, orientation)
})

test('vertical dragging follows the model after the elevation convention fix', () => {
  assert.ok(draggedPitch(DEFAULT_VIEW.pitch, 20) > DEFAULT_VIEW.pitch)
  assert.ok(draggedPitch(DEFAULT_VIEW.pitch, -20) < DEFAULT_VIEW.pitch)
  assert.equal(draggedPitch(DEFAULT_VIEW.pitch, 10000), PITCH_LIMITS.max)
  assert.equal(draggedPitch(DEFAULT_VIEW.pitch, -10000), PITCH_LIMITS.min)
})

test('joint focus targets the selected joint frame instead of a fixed robot center', async () => {
  const { jointFocus } = await import('../src/lib/preview.js')
  const model = { bodies: [{ parent: -1, joint: -1, p: [0,0,.2], q: [1,0,0,0], axis: [0,0,1] },
    { parent: 0, joint: 3, p: [.1,0,.05], q: [1,0,0,0], axis: [1,0,0] }] }
  assert.deepEqual(jointFocus(model, Array(15).fill(0), [1,0,0,0], 3), [.1,0,.25])
  assert.equal(jointFocus(model, [], [1,0,0,0], 5), null)
})

test('calibration camera looks along the world joint axis so its rotation plane faces the screen', async () => {
  const { jointCamera } = await import('../src/lib/preview.js')
  for (const axis of [[1,0,0], [0,1,0], [0,0,1], [.2,.3,.7]]) {
    const model = { bodies: [{ parent:-1, joint:3, p:[0,0,.2], q:[1,0,0,0], axis }] }
    const view = jointCamera(model, [], [1,0,0,0], 3, .8, .3)
    const toward = [-Math.sin(view.yaw)*Math.cos(view.pitch), -Math.cos(view.yaw)*Math.cos(view.pitch), Math.sin(view.pitch)]
    const dot = toward.reduce((sum,v,i) => sum+v*axis[i],0)/Math.hypot(...axis)
    assert.ok(Math.abs(dot) > .999999)
    assert.ok(view.pitch >= PITCH_LIMITS.min && view.pitch <= Math.PI/2)
  }
  assert.equal(jointCamera({bodies:[]}, [], null, 5, .8, .3), null)
})

test('axis observation includes the parent frame rotation', async () => {
  const { jointCamera } = await import('../src/lib/preview.js')
  const q = [Math.cos(Math.PI/8), 0, Math.sin(Math.PI/8), 0]
  const model = { bodies: [{parent:-1,joint:3,p:[0,0,.2],q,axis:[0,0,1]}] }
  const view = jointCamera(model, [], null, 3, .8, .3)
  const toward = [-Math.sin(view.yaw)*Math.cos(view.pitch), -Math.cos(view.yaw)*Math.cos(view.pitch), Math.sin(view.pitch)]
  assert.ok(Math.abs((toward[0]+toward[2])/Math.sqrt(2)) > .999999)
})

test('left and right legs use opposite observation sides; hip yaw uses front at the lower pitch limit', async () => {
  const { readFile } = await import('node:fs/promises')
  const { parseMesh, jointCamera } = await import('../src/lib/preview.js')
  const raw = await readFile(new URL('../../assets/duck.bin', import.meta.url))
  const model = parseMesh(raw.buffer.slice(raw.byteOffset, raw.byteOffset+raw.byteLength))
  const pose = [0,-.0873,-.4579,-.0049,.453,.3491,.3491,0,0,-.0873,0,.0873,.4579,.0049,-.453]
  const direction = view => [-Math.sin(view.yaw)*Math.cos(view.pitch),-Math.cos(view.yaw)*Math.cos(view.pitch),Math.sin(view.pitch)]
  for (const left of [1,2,3,4]) {
    const a = jointCamera(model,pose,null,left,.8,.3), b = jointCamera(model,pose,null,left+10,.8,.3)
    const component = left===1 ? 0 : 1
    assert.ok(direction(a)[component] > .9)
    assert.ok(direction(b)[component] < -.9)
    assert.equal(a.yaw, jointCamera(model,pose,null,left,-2,.1).yaw, 'leg side must not depend on the previous view')
  }
  for (const index of [0,10]) {
    const view = jointCamera(model,pose,null,index,.8,.3)
    assert.equal(view.pitch,PITCH_LIMITS.min)
    assert.ok(direction(view)[0] > .8, 'front view is on the robot positive-X side')
    assert.ok(Math.abs(direction(view)[1]) < 1e-9)
  }
})
