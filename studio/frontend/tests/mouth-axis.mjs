import test from 'node:test'
import assert from 'node:assert/strict'
import {bodyPoses,composePose} from '../src/lib/preview.js'
const model = () => ({meshes:[],bodies:[
  {parent:-1,joint:5,p:[0,0,0],q:[1,0,0,0],axis:[0,1,0]},
  {parent:0,joint:8,p:[.1,0,0],q:[1,0,0,0],axis:[1,0,0]},
],parts:[.01,.02,.03].map(x=>({body:1,mesh:0,p:[x,0,0],q:[1,0,0,0],rgb:[0,0,0]}))})
const metadata={bodies:['neck','jaw_soft'],parts:['jaw','jaw_soft','soft_mouth_top'],binary_sha256:'test'}
const point=(m,i,angle)=>{const a=Array(15).fill(0);a[9]=angle;return composePose(bodyPoses(m.bodies,a,null).poses[m.parts[i].body],m.parts[i]).p}
const close=(a,b)=>a.forEach((x,i)=>assert.ok(Math.abs(x-b[i])<1e-9,`${a} != ${b}`))
test('temporary mouth joint moves jaw and its follower, keeps upper mouth fixed and preserves geometry at zero',async()=>{
  const {makeMouthRig,updateMouthPivot}=await import('../src/lib/mouth-axis.js')
  const source=model(),rig=makeMouthRig(source,metadata,Array(15).fill(0))
  assert.equal(source.bodies.length,2)
  assert.equal(source.parts[0].body,1)
  const stable=rig.model
  updateMouthPivot(rig,[0,0,0],1)
  close(rig.model.bodies[rig.hingeBody].axis,[0,1,0])
  for(let i=0;i<3;i++)close(point(rig.model,i,0),point(source,i,0))
  close(point(rig.model,0,Math.PI/2),[.1,0,-.01])
  close(point(rig.model,1,Math.PI/2),[.1,0,-.02])
  close(point(rig.model,2,Math.PI/2),[.13,0,0])
  updateMouthPivot(rig,[5,2,-3],-1)
  assert.equal(rig.model,stable,'editing the pivot must not re-upload all mesh buffers')
  for(let i=0;i<3;i++)close(point(rig.model,i,0),point(source,i,0))
})
test('export includes the head coordinate frame, mm position, axis direction and part assignment',async()=>{
  const {makeMouthRig,updateMouthPivot,mouthAxisProfile}=await import('../src/lib/mouth-axis.js')
  const rig=makeMouthRig(model(),metadata,Array(15).fill(0))
  updateMouthPivot(rig,[1,2,3],-1)
  const p=mouthAxisProfile(rig,[1,2,3])
  assert.equal(p.parent_body,'jaw_soft')
  assert.deepEqual(p.position_mm,[1,2,3])
  close(p.axis_parent,[0,-1,0])
  assert.deepEqual(p.moving_parts,['jaw','jaw_soft'])
  assert.deepEqual(p.fixed_parts,['soft_mouth_top'])
  assert.throws(()=>updateMouthPivot(rig,[NaN,0,0],1),/坐标/)
})
test('actual part names are bound to the binary and the temporary axis is parallel to the neck',async()=>{
  const {readFile}=await import('node:fs/promises')
  const {createHash}=await import('node:crypto')
  const {parseMesh,rotateVector}=await import('../src/lib/preview.js')
  const {makeMouthRig}=await import('../src/lib/mouth-axis.js')
  const raw=await readFile(new URL('../../assets/duck.bin',import.meta.url))
  const meta=JSON.parse(await readFile(new URL('../public/duck.parts.json',import.meta.url),'utf8'))
  assert.equal(createHash('sha256').update(raw).digest('hex'),meta.binary_sha256)
  const source=parseMesh(raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.byteLength)),rig=makeMouthRig(source,meta)
  const {poses,frames}=bodyPoses(rig.model.bodies,rig.reference,null)
  const neck=rig.model.bodies.findIndex(b=>b.joint===5)
  const a=rotateVector(frames[neck].q,rig.model.bodies[neck].axis)
  const b=rotateVector(poses[rig.headBody].q,rig.axis)
  const dot=a.reduce((sum,x,i)=>sum+x*b[i],0)/(Math.hypot(...a)*Math.hypot(...b))
  assert.ok(Math.abs(dot)> .999999)
  for(let i=0;i<source.parts.length;i++) {
    assert.equal(rig.model.parts[i].body===rig.hingeBody,['jaw','jaw_soft'].includes(meta.parts[i]))
  }
})
test('export direction updates immediately even when animation is paused',async()=>{
  const {makeMouthRig,mouthAxisProfile}=await import('../src/lib/mouth-axis.js')
  const rig=makeMouthRig(model(),metadata,Array(15).fill(0))
  close(mouthAxisProfile(rig,[0,0,0],-1).axis_parent,[0,-1,0])
})
test('confirmed mouth coordinates supply animation, arrow axis and focus without changing the source model',async()=>{
  const {readFile}=await import('node:fs/promises')
  const {parseMesh,jointCamera}=await import('../src/lib/preview.js')
  const {approvedMouthModel,APPROVED_MOUTH_AXIS}=await import('../src/lib/mouth-axis-approved.js')
  const {modelFingerprint}=await import('../src/lib/model-fingerprint.js')
  const raw=await readFile(new URL('../../assets/duck.bin',import.meta.url))
  const buffer=raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.byteLength)
  const source=parseMesh(buffer),approved=approvedMouthModel(source,modelFingerprint(buffer))
  assert.deepEqual(APPROVED_MOUTH_AXIS.position_mm,[3.1,0,-18])
  const hinge=approved.bodies.find(b=>b.joint===9)
  close(hinge.p,[.0031,0,-.018])
  assert.ok(hinge.axis[1]>.999999)
  assert.equal(source.bodies.some(b=>b.joint===9),false)
  assert.ok(jointCamera(approved,APPROVED_MOUTH_AXIS.reference_pose_rad,null,9,.8,.3))
  const meta=JSON.parse(await readFile(new URL('../public/duck.parts.json',import.meta.url),'utf8'))
  for(const name of ['jaw','jaw_soft','soft_mouth_top']) {
    const i=meta.parts.indexOf(name)
    close(point(approved,i,0),point(source,i,0))
    const before=point(approved,i,0),after=point(approved,i,.3)
    const distance=Math.hypot(...after.map((x,j)=>x-before[j]))
    assert.equal(distance>1e-6,name!=='soft_mouth_top')
  }
  assert.throws(()=>approvedMouthModel(source,'wrong'),/模型版本/)
})

test('positive mouth calibration opens downward and negative angles rotate the opposite way', async () => {
  const { readFile } = await import('node:fs/promises')
  const { parseMesh, rotateVector } = await import('../src/lib/preview.js')
  const { approvedMouthModel, APPROVED_MOUTH_AXIS } = await import('../src/lib/mouth-axis-approved.js')
  const { modelFingerprint } = await import('../src/lib/model-fingerprint.js')
  const { directionDemoSign } = await import('../src/lib/commissioning.ts')
  const raw = await readFile(new URL('../../assets/duck.bin', import.meta.url))
  const buffer = raw.buffer.slice(raw.byteOffset, raw.byteOffset + raw.byteLength)
  const model = approvedMouthModel(parseMesh(buffer), modelFingerprint(buffer))
  const metadata = JSON.parse(await readFile(new URL('../public/duck.parts.json', import.meta.url), 'utf8'))
  const jaw = model.parts[metadata.parts.indexOf('jaw')]
  function vertices(degrees) {
    const angles = [...APPROVED_MOUTH_AXIS.reference_pose_rad]
    angles[9] = degrees * Math.PI / 180
    const pose = composePose(bodyPoses(model.bodies, angles, null).poses[jaw.body], jaw)
    return model.meshes[jaw.mesh].vertices.map(vertex => rotateVector(pose.q, vertex).map((x, i) => x + pose.p[i]))
  }
  const neutral = vertices(0)
  const tip = neutral.reduce((best, p, i) => p[0] > neutral[best][0] ? i : best, 0)
  assert.equal(directionDemoSign(9), 1, 'mouth calibration requests opening only')
  assert.ok(vertices(10)[tip][2] < neutral[tip][2], 'positive angle must lower the front of the lower beak')
  assert.ok(vertices(-10)[tip][2] > neutral[tip][2], 'negative angle must rotate in the opposite direction')
})
