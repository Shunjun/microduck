import type { DebugState } from './model'
import { parseOffset } from './zero-offsets'
import { angleForTicks, ticksForAngle, presetAngles, limitDraftFromAngles, anglesFromLimitDraft } from './joint-limits'
import { installationDirection, encoderDirection } from './commissioning'

export interface ServoGuideDraft { installation?: 1 | -1; limits?: [string, string]; offset?: string; output?: string; previewBase?: number; previewGoal?: number; previewApplied?: boolean }
export type ServoGuideDrafts = Record<number, ServoGuideDraft>
export function guideJoint(state: DebugState, index: number, driver: string | undefined, drafts: ServoGuideDrafts) {
  const joint = state.settings[index]
  const draft = drafts[joint.id] ?? {}
  const confirmed = state.calibration_required === false || !!state.joint_calibrated[index]
  const installation = draft.installation ?? (confirmed ? installationDirection(joint.direction, driver, joint.id) : null) ?? 1
  const sign = encoderDirection(installation, driver, joint.id)
  const referenceDegrees = state.reference[index] * 180 / Math.PI
  const reference = state.reference_ticks?.[index] ?? Math.round((joint.zero_ticks??2048) + referenceDegrees * sign * 4096 / 360)
  const saved = confirmed && joint.direction != null && joint.min_ticks != null && joint.max_ticks != null
    ? [angleForTicks(joint.min_ticks, reference, referenceDegrees, joint.direction), angleForTicks(joint.max_ticks, reference, referenceDegrees, joint.direction)].sort((a,b)=>a-b) as [number,number] : null
  const limitsDraft = draft.limits ?? limitDraftFromAngles(saved ?? presetAngles(index))
  const angles = anglesFromLimitDraft(limitsDraft)
  const ticks: [number,number] = [ticksForAngle(angles[0],reference,referenceDegrees,sign),ticksForAngle(angles[1],reference,referenceDegrees,sign)]
  const minTicks = Math.min(...ticks), maxTicks = Math.max(...ticks)
  const previewValid = angles.every(Number.isFinite) && angles[0] < angles[1] && minTicks >= 0 && maxTicks <= 4095
  const valid = previewValid && minTicks <= reference && reference <= maxTicks
  const reading = state.readings?.find(r=>r.id===joint.id)
  const hardwareOffset = reading?.offset_ticks ?? joint.offset_ticks
  const offset = draft.offset == null ? hardwareOffset : parseOffset(draft.offset)
  const offsetValid = offset == null || Number.isInteger(offset) && Math.abs(offset) <= 4095
  const delta = offset != null && hardwareOffset != null ? offset - hardwareOffset : 0
  const ceiling = state.joint_states?.find(j=>j.id===joint.id)?.output_ceiling ?? reading?.output_limit
  const output = draft.output ?? (ceiling == null ? '' : String(ceiling/10))
  const outputTicks = output.trim()==='' ? NaN : Number(output)*10
  const outputValid = Number.isInteger(outputTicks) && outputTicks>=0 && outputTicks<=1000
  return { joint, installation, sign, reference, referenceDegrees, limitsDraft, angles, ticks, minTicks, maxTicks, valid, previewValid,
    hardwareOffset, offset, offsetValid, delta, output, outputTicks, outputValid, ceiling }
}

/** Capture a commanded goal, not delayed feedback; retain it while its preview is in flight. */
export function fineTuneBase(state: DebugState, id: number, draft: ServoGuideDraft = {}, pending = false) {
  const control=state.joint_states.find(j=>j.id===id)
  const reading=state.readings.find(j=>j.id===id)
  const live=control?.target_ticks??reading?.ticks
  if (live==null) throw Error('等待读取当前目标位置')
  if (control?.mode==='off'||draft.previewApplied===false) return live
  if (draft.previewBase!=null && (pending||control?.mode==='moving'||control?.target_ticks==null||control.target_ticks===draft.previewGoal)) return draft.previewBase
  const offset=reading?.offset_ticks
  const delta=offset!=null && draft.offset!=null ? parseOffset(draft.offset)-offset : 0
  return live-delta
}

/** Preview in the unchanged hardware frame; never add each edit to measured feedback. */
export function fineTuneTarget(baseTarget: number, baseOffset: number, offset: number) {
  const target = baseTarget + offset - baseOffset
  if (![baseTarget,baseOffset,offset,target].every(Number.isInteger) || Math.abs(offset)>4095 || target<0 || target>4095) throw Error('零位微调目标超出编码器范围')
  return target
}
export function fineTunePreview(state: DebugState,id: number,draft: ServoGuideDraft,offset: number,pending=false) {
  if (!Number.isInteger(offset)||Math.abs(offset)>4095) throw Error('零位偏移必须是 −4095～4095 内的整数刻度')
  const control=state.joint_states.find(j=>j.id===id)
  if (!control || control.mode==='off') return {
    target:null,
    draft:{...draft,offset:String(offset),previewBase:undefined,previewGoal:undefined,previewApplied:false},
  }
  const hardwareOffset=state.readings.find(j=>j.id===id)?.offset_ticks
  if(hardwareOffset==null) throw Error('等待读取硬件零位偏移')
  const base=fineTuneBase(state,id,draft,pending)
  const target=fineTuneTarget(base,hardwareOffset,offset)
  return {target,draft:{...draft,offset:String(offset),previewBase:base,previewGoal:target,previewApplied:true}}
}

export async function saveGuideJoints(state: DebugState, driver: string | undefined, drafts: ServoGuideDrafts,
  run: (op: string, fields: Record<string,unknown>) => Promise<DebugState>, selectedId?: number) {
  if (selectedId!=null && !state.settings.some(j=>j.id===selectedId)) throw Error('未知舵机')
  const joints = state.settings.flatMap((joint,i)=>selectedId==null||joint.id===selectedId ? [{index:i,...guideJoint(state,i,driver,drafts)}] : [])
  for(const j of joints) {
    const name=`舵机 ${j.joint.id}：`
    if(!j.angles.every(Number.isFinite))throw Error(name+'限位角度尚未输入完整')
    if(j.angles[0]>=j.angles[1])throw Error(name+'负向限位必须小于正向限位')
    if(!j.previewValid)throw Error(name+'限位换算后超出 0～4095 刻度范围')
    if(!j.valid)throw Error(name+'限位必须包含已标定的参考姿态')
    if(!j.offsetValid)throw Error(name+'零位偏移必须是 −4095～4095 内的整数')
    if(drafts[j.joint.id]?.output!=null&&!j.outputValid)throw Error(name+'输出上限必须是 0～100%，精度为 0.1%')
  }
  let result = state
  for (const j of joints) {
    const i=j.index
    const offsetChanged = j.offset != null && j.offset !== j.hardwareOffset
    const outputChanged = drafts[j.joint.id]?.output != null && j.outputTicks !== j.ceiling
    const settingsChanged = j.joint.direction !== j.sign || j.joint.min_ticks !== j.minTicks || j.joint.max_ticks !== j.maxTicks
    if (!offsetChanged && !outputChanged && !settingsChanged && (state.calibration_required === false || state.joint_calibrated[i])) continue
    if (offsetChanged || outputChanged || state.calibration_required === false) {
      result = await run('joint_adjustment', {id:j.joint.id, direction:j.sign, min_ticks:j.minTicks,max_ticks:j.maxTicks,
        offset:offsetChanged?j.offset:null, expected_offset:offsetChanged?j.hardwareOffset:null,
        output_limit:outputChanged?j.outputTicks:null})
      continue
    }
    if (state.joint_calibrated[i] && j.joint.direction === j.sign && j.joint.min_ticks === j.minTicks && j.joint.max_ticks === j.maxTicks) continue
    result = await run('joint_calibration', {id:j.joint.id,direction:j.sign,min_ticks:j.minTicks,max_ticks:j.maxTicks,mirror:false})
  }
  return result
}

export function resetGuideJoint(state: DebugState,drafts: ServoGuideDrafts,id: number,pending=false) {
  const draft=drafts[id]
  const control=state.joint_states.find(j=>j.id===id)
  const reading=state.readings.find(j=>j.id===id)
  const target=draft?.previewApplied && draft.offset!=null && Number(draft.offset)!==reading?.offset_ticks && control?.mode!=='off'
    ? fineTuneBase(state,id,draft,pending) : null
  return {target,drafts:Object.fromEntries(Object.entries(drafts).filter(([key])=>Number(key)!==id))}
}
