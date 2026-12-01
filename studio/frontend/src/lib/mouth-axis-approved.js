// User-confirmed visual calibration. Servo zeros and the training MJCF are unchanged.
import metadata from '../../public/duck.parts.json' with {type:'json'}
import profile from './mouth-axis-profile.json' with {type:'json'}
import { makeMouthRig, updateMouthPivot } from './mouth-axis.js'
export const APPROVED_MOUTH_AXIS = profile
export function approvedMouthModel(source, fingerprint) {
  if (fingerprint !== metadata.binary_crc32 || metadata.binary_sha256 !== profile.model_sha256)
    throw Error('预览模型版本与嘴部转轴配置不匹配，请更新整套网页资源')
  if (profile.parent_body !== 'jaw_soft' || profile.zero_angle !== 'original_cad_pose' || source.bodies.some(b => b.joint === 9))
    throw Error('嘴部预览关节配置与基础模型不匹配')
  const rig = makeMouthRig(source, metadata, profile.reference_pose_rad)
  const length = Math.hypot(...profile.axis_parent)
  if (!length || !profile.axis_parent.every(Number.isFinite)) throw Error('嘴部预览旋转轴无效')
  rig.axis = profile.axis_parent.map(value => value/length)
  updateMouthPivot(rig, profile.position_mm, 1)
  return rig.model
}
