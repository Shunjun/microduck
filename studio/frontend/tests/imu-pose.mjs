import test from 'node:test'
import assert from 'node:assert/strict'
import { imuPoseView } from '../src/lib/imu-pose.ts'
import { rotateVector } from '../src/lib/pose-math.js'
test('IMU examples tilt the whole body forward and towards the duck own left',()=>{
 const upright=imuPoseView('upright'),forward=imuPoseView('forward'),left=imuPoseView('left')
 assert.deepEqual(rotateVector(upright.orientation,[0,0,1]),[0,0,1])
 const a=rotateVector(forward.orientation,[0,0,1]),b=rotateVector(left.orientation,[0,0,1])
 assert.ok(a[0]>.7&&Math.abs(a[1])<1e-8)
 assert.ok(b[1]>.7&&Math.abs(b[0])<1e-8)
 assert.deepEqual(forward.angles,upright.angles)
 assert.deepEqual(left.angles,upright.angles)
 assert.equal(forward.camera.yaw,0)
 assert.equal(left.camera.yaw,-Math.PI/2)
})
