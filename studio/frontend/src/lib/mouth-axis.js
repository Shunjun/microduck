// Visual hinge for the approved preview and temporary editor; no policy or servo calibration is changed.
import { bodyPoses, rotateVector } from './pose-math.js'
export const MOUTH_EDITOR_POSE = [0,-.0873,-.4579,-.0049,.453,.3491,.3491,0,0,0,0,.0873,.4579,.0049,-.453]
export function makeMouthRig(source, metadata, reference = MOUTH_EDITOR_POSE) {
  if (metadata.parts.length !== source.parts.length || metadata.bodies.length !== source.bodies.length)
    throw Error('模型名称映射与几何数据不匹配')
  const headBody = metadata.bodies.indexOf('jaw_soft')
  const neckBody = source.bodies.findIndex(b => b.joint === 5)
  if (headBody < 0 || neckBody < 0) throw Error('缺少头部或颈部关节')
  const moving = metadata.parts.flatMap((name,i) => ['jaw','jaw_soft'].includes(name) && source.parts[i].body === headBody ? [i] : [])
  if (moving.length !== 2 || !metadata.parts.includes('soft_mouth_top')) throw Error('无法识别完整的上下喙部件')
  const { poses, frames } = bodyPoses(source.bodies, reference, null)
  const worldAxis = rotateVector(frames[neckBody].q, source.bodies[neckBody].axis)
  const headQ = poses[headBody].q
  const localAxis = rotateVector([headQ[0], ...headQ.slice(1).map(x => -x)], worldAxis)
  const norm = Math.hypot(...localAxis)
  if (!norm) throw Error('颈部旋转轴无效')
  const model = { ...source,
    bodies: source.bodies.map(b => ({...b, p:[...b.p], q:[...b.q], axis:[...b.axis]})),
    parts: source.parts.map(p => ({...p, p:[...p.p], q:[...p.q]})),
  }
  const hingeBody = model.bodies.length, axis = localAxis.map(x => x/norm)
  const sources = moving.map(index => ({index, p:[...source.parts[index].p]}))
  const jaw = moving.find(i => metadata.parts[i] === 'jaw')
  const initial = source.parts[jaw].p.map(x => x*1000)
  model.bodies.push({parent:headBody,joint:9,p:[0,0,0],q:[1,0,0,0],axis:[...axis]})
  for (const index of moving) model.parts[index].body = hingeBody
  const rig = {model,headBody,hingeBody,axis,sources,initial,metadata,reference:[...reference]}
  updateMouthPivot(rig,initial,1)
  return rig
}
export function updateMouthPivot(rig, positionMm, sign = 1) {
  if (positionMm.length !== 3 || !positionMm.every(x => Number.isFinite(x) && Math.abs(x) <= 1000) || ![1,-1].includes(sign))
    throw Error('轴心坐标或方向无效')
  const p = positionMm.map(x => x/1000)
  rig.model.bodies[rig.hingeBody].p = p
  rig.model.bodies[rig.hingeBody].axis = rig.axis.map(x => x*sign)
  for (const source of rig.sources) rig.model.parts[source.index].p = source.p.map((x,i) => x-p[i])
}
export function mouthAxisProfile(rig, positionMm, sign) {
  return { schema:'microduck.preview.mouth-axis.v1', parent_body:'jaw_soft',
    position_mm: positionMm.map(x => Number(x.toFixed(4))),
    axis_parent:(sign == null ? rig.model.bodies[rig.hingeBody].axis : rig.axis.map(x => x*sign)).map(x => Number(x.toFixed(9))),
    zero_angle:'original_cad_pose',
    moving_parts:['jaw','jaw_soft'], fixed_parts:['soft_mouth_top'],
    reference_pose_rad:rig.reference, model_sha256:rig.metadata.binary_sha256 }
}
