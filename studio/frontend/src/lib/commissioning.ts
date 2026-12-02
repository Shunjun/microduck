import type { DebugState, Hardware } from './model'

export function debugModeRequest(mode: DebugState['mode'], draft: string, currentP: number) {
  // An unfinished gain input must never prevent unloading.
  if (mode === 'off') return { mode, p: currentP }
  const p = Number(draft)
  if (!draft.trim() || !Number.isInteger(p) || p < 0 || p > 254)
    throw Error('P 请输入 0～254 的整数')
  return { mode, p }
}

interface SerialVerification {
  save: () => Promise<void>
  hardware: () => Promise<Hardware>
  probe: () => Promise<DebugState>
  wait?: () => Promise<void>
}
export async function saveAndVerifyPort({ save, hardware, probe, wait = () => new Promise(resolve => setTimeout(resolve, 100)) }: SerialVerification) {
  await save()
  for (let attempt = 0; attempt < 50; attempt++) {
    const info = await hardware()
    if (info.restart_required) throw Error('配置已保存，请重启 robotd 使新驱动生效后再验证')
    if (info.bus_status !== 'reconfiguring') {
      const count = servoResponseCount(await probe())
      if (!count) throw Error('配置已保存，但此串口没有读到有效舵机，请检查驱动、串口、波特率和供电')
      return { info, count }
    }
    await wait()
  }
  throw Error('配置已保存，串口仍在重连，请稍后重试')
}

export const demoDegrees = (index: number) => index === 9 ? 5 : 10
export const DIRECTION_MIN_TICKS = 8
export const configuredDirection = (direction?: number | null): 1 | -1 => direction === -1 ? -1 : 1
// Backend `direction` remains the raw encoder-to-RL multiplier. UI installation
// direction is relative to the standard assembly, never the encoder sign alone.
export function standardEncoderDirection(driver: string | undefined, id: number): 1 | -1 {
  // Standard assembly: reference directions.json records all 15 HD1910 signs -1.
  // Our mouth preview axis was subsequently reversed to make positive mean open,
  // so ID 34 has the opposite baseline to that reference. XL330 is unchanged.
  const ids = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14]
  return driver === 'feetech1910' && ids.includes(id) && id !== 34 ? -1 : 1
}
export function installationDirection(direction: number | null | undefined, driver: string | undefined, id: number): 1 | -1 | null {
  if (direction !== 1 && direction !== -1) return null
  return direction * standardEncoderDirection(driver, id) as 1 | -1
}
export function encoderDirection(installation: 1 | -1, driver: string | undefined, id: number): 1 | -1 {
  return installation * standardEncoderDirection(driver, id) as 1 | -1
}
// The symmetric CAD reverses model angles across the two legs, not encoder directions.
export const directionDemoSign = (index: number): 1 | -1 => index >= 10 ? -1 : 1
export interface DirectionCalibration { jointId: number; startTicks: number; demonstrationSign: 1 | -1 }
export function beginDirectionCalibration(jointId: number, ticks: number, index: number): DirectionCalibration {
  if (!Number.isInteger(ticks) || ticks < -32767 || ticks > 32767) throw Error('当前舵机读数不可用')
  return { jointId, startTicks: ticks, demonstrationSign: directionDemoSign(index) }
}
export function confirmDirectionCalibration(sample: DirectionCalibration, jointId: number, ticks: number): 1 | -1 {
  if (sample.jointId !== jointId) throw Error('舵机已切换，请重新校准')
  const direction = observedDirection(sample.startTicks,
    sample.demonstrationSign === 1 ? ticks : undefined,
    sample.demonstrationSign === -1 ? ticks : undefined)
  if (direction == null) throw Error('位移太小或读数无效，请沿图示方向安全轻转至少 8 刻度（约 0.70°）后再确认')
  return direction === 1 ? 1 : -1
}
export function servoResponseCount(state: Pick<DebugState, 'readings'> | null) {
  return state?.readings.filter(r => Number.isInteger(r.ticks) && !r.error).length ?? 0
}
export function referenceOffsetDegrees(ticks: number | null | undefined, reference: number | null | undefined, direction: number | null | undefined) {
  if (ticks == null || reference == null || (direction !== 1 && direction !== -1)) return null
  return ((ticks - reference) * direction * 360) / 4096
}
export function observedDirection(start: number | undefined, positive: number | undefined, negative: number | undefined) {
  if (start == null || !Number.isInteger(start) || start < -32767 || start > 32767) return null
  const signs: number[] = []
  for (const [sample, expected] of [[positive, 1], [negative, -1]] as const) {
    if (sample == null) continue
    if (!Number.isInteger(sample) || sample < -32767 || sample > 32767 || Math.abs(sample-start) < DIRECTION_MIN_TICKS) return null
    signs.push(Math.sign(sample-start) * expected)
  }
  return signs.length && signs.every(sign => sign === signs[0]) ? signs[0] : null
}
export function demoPose(reference: number[], index: number, fraction: number) {
  const result = [...reference]
  result[index] += fraction * demoDegrees(index) * Math.PI / 180
  return result
}
export function guidedJointsReady(state: DebugState | null) {
  return !!state && state.joint_calibrated.length === 15 && state.joint_calibrated.every(Boolean)
}

export function validGuidedEndpoints(first: number | undefined, second: number | undefined, reference: number) {
  if (first == null || second == null) return false
  if (![first, second, reference].every(v => Number.isInteger(v) && v >= -32767 && v <= 32767)) return false
  return first !== second && reference >= Math.min(first, second) && reference <= Math.max(first, second)
}

interface ReferenceStepActions {
  enter?: () => Promise<unknown>
  prepare: () => Promise<unknown>
  follow: () => Promise<unknown>
  advance: () => void
}
export async function startReferenceStep({ enter, prepare, follow, advance }: ReferenceStepActions) {
  await enter?.()
  await prepare()
  await follow()
  advance()
}

interface DebugSwitchActions {
  run: (op: string, fields?: Record<string, unknown>) => Promise<unknown>
  started?: () => void
}
export async function setDebugEnabled(enabled: boolean, _commissioning: boolean, _p: number, { run, started }: DebugSwitchActions) {
  await run(enabled ? 'enter' : 'exit')
  if (enabled) started?.()
}
export function resumeCalibrationStep(state: DebugState | null, serialVerified = true, presetZero = false) {
  if (!serialVerified || !state) return 0
  if (!presetZero && !state.reference_ticks) return 1
  if (!guidedJointsReady(state)) return 2
  const mount = state.imu_mount
  if ((state.imu_calibration?.upright && !state.imu_calibration.complete) || state.imu_candidate || !mount || mount.length !== 4 || !mount.every(Number.isFinite) || Math.abs(mount.reduce((sum, x) => sum + x*x, 0) - 1) > 1e-6) return 3
  return 4
}

export type ImuPose = 'upright' | 'forward' | 'left'
type CalibrationRun = (op: string, fields?: Record<string, unknown>) => Promise<DebugState>
export function captureImuPose(run: CalibrationRun, pose: ImuPose) {
  return run('imu_pose_capture', { pose })
}
export async function levelSavedImu(run: CalibrationRun) {
  await run('imu_capture')
  return run('imu_save')
}

export async function startZeroCalibration(run: CalibrationRun, state: DebugState | null) {
  await startReferenceStep({
    enter: state?.active ? undefined : () => run('enter'),
    prepare: () => run('reference_prepare'),
    follow: () => run('mode', { mode: 'follow', p: state?.p ?? 20 }),
    advance: () => {},
  })
}
export async function verifySerialStep(run: CalibrationRun, presetZero = false) {
  const state = await run('probe')
  if (!servoResponseCount(state)) throw Error('当前串口没有读到有效舵机，请检查连接')
  return { state, step: resumeCalibrationStep(state, true, presetZero) }
}

interface LimitMoveInput {
  state: Pick<DebugState, 'active' | 'joint_states' | 'readings'>
  fresh: boolean
  id: number
  ticks: number
  endpoints: number[]
  reference: number
  validEndpoints: boolean
}
export function limitMoveRequest({ state, fresh, id, ticks, endpoints, reference, validEndpoints }: LimitMoveInput) {
  const problem = jointMotionProblem(state, fresh, id)
  if (problem) throw Error(problem)
  const [min_ticks, max_ticks] = endpoints
  if (!validEndpoints || endpoints.length !== 2 || min_ticks >= max_ticks || !validGuidedEndpoints(min_ticks, max_ticks, reference))
    throw Error('请先设置包含标准姿态的有效限位')
  if (min_ticks < 0 || max_ticks > 4095) throw Error('当前预览限位必须在 0～4095 刻度范围内')
  if (!Number.isInteger(ticks) || ticks < 0 || ticks > 4095) throw Error('移动目标必须在 0～4095 刻度范围内')
  return { id, ticks, min_ticks, max_ticks }
}


export function jointMotionProblem(state: Pick<DebugState, 'active' | 'joint_states' | 'readings'>, fresh: boolean, id: number) {
  if (!state.active) return '请先开启调试模式'
  const joint = state.joint_states.find(joint => joint.id === id)
  if (joint?.mode === 'moving') return '请等待当前关节移动完成'
  if (joint?.mode !== 'hold' && joint?.mode !== 'follow') return '请先让当前关节进入保持或跟随状态'
  const reading = state.readings.find(reading => reading.id === id)
  if (!fresh || !Number.isInteger(reading?.ticks) || reading?.error) return '请等待当前关节的新鲜有效读数'
  if (reading?.torque !== true) return '请先让当前关节进入保持或跟随状态'
  return null
}

export function uniformJointMode(states: DebugState['joint_states'] | undefined): DebugState['mode'] | '' {
  if (!states?.length) return ''
  const mode = states[0].mode
  return mode !== 'moving' && states.every(joint => joint.mode === mode) ? mode : ''
}
export async function applyDebugGain(run: DebugSwitchActions['run'], draft: string) {
  const { p } = debugModeRequest('hold', draft, 0)
  return run('gain', { id: null, p })
}
