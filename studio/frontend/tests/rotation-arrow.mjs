import test from 'node:test'
import assert from 'node:assert/strict'
import { rotationArrow } from '../src/lib/rotation-arrow.js'
import { bodyPoses } from '../src/lib/preview.js'

const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
const dot = (a, b) => a.reduce((sum, x, i) => sum+x*b[i], 0)

test('3D arrow follows the right hand rule around the actual joint axis in both directions', () => {
  for (const axis of [[0, 0, 1], [0, 1, 0], [-1, 0, 0], [1, 2, 3]]) {
    for (const sign of [-1, 1]) {
      const arrow = rotationArrow(axis, sign)
      const radial = arrow.head.map((x, i) => x - arrow.axis[i] * arrow.offset)
      const tangent = arrow.tip.map((x, i) => x - arrow.head[i])
      assert.ok(sign * dot(arrow.axis, cross(radial, tangent)) > 0)
      assert.ok(Math.abs(dot(radial, arrow.axis)) < 1e-9)
      assert.ok(arrow.vertices.length > 0 && arrow.vertices.length % 18 === 0)
      assert.ok([...arrow.vertices].every(Number.isFinite))
    }
  }
  assert.equal(rotationArrow([0, 0, 1], 0), null)
  assert.equal(rotationArrow([0, 0, 0], 1), null)
})

test('arrow anchor uses the joint frame before its own animation and inherits parent rotations', () => {
  const bodies = [
    { parent: -1, joint: 0, p: [0, 0, .1], q: [1, 0, 0, 0], axis: [0, 0, 1] },
    { parent: 0, joint: 1, p: [1, 0, 0], q: [1, 0, 0, 0], axis: [0, 1, 0] },
  ]
  const a = bodyPoses(bodies, [Math.PI/2, 0])
  const b = bodyPoses(bodies, [Math.PI/2, .8])
  assert.deepEqual(a.frames[1], b.frames[1])
  assert.ok(Math.abs(a.frames[1].p[0]) < 1e-9)
  assert.ok(Math.abs(a.frames[1].p[1] - 1) < 1e-9)
  assert.notDeepEqual(a.poses[1], b.poses[1])
})
