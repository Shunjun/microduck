import type { ZeroOffsetJoint } from './model'

export function offsetTarget(joint: ZeroOffsetJoint, offset: number) {
  if (!Number.isInteger(offset) || offset < -4095 || offset > 4095) throw Error('偏移必须是 −4095～4095 内的整数刻度')
  const target = joint.start_ticks + offset - joint.initial_offset
  if (target < 0 || target > 4095) throw Error('该偏移的预览目标超出当前编码器坐标范围')
  return target
}
export function offsetRange(joint: ZeroOffsetJoint): [number, number] {
  return [Math.max(-4095, joint.initial_offset - joint.start_ticks), Math.min(4095, joint.initial_offset + 4095 - joint.start_ticks)]
}
export function parseOffset(text: string) {
  return /^-?\d+$/.test(text) ? Number(text) : NaN
}
