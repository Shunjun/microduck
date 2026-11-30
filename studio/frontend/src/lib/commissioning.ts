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
export async function setDebugEnabled(enabled: boolean, commissioning: boolean, p: number, { run, started }: DebugSwitchActions) {
  if (!enabled) { await run('exit'); return }
  await run('enter')
  if (commissioning) {
    await run('reference_prepare')
    await run('mode', { mode: 'follow', p })
  }
  started?.()
}
export function resumeCalibrationStep(state: DebugState | null) {
  if (!state?.active || !state.calibration_temporary) return 0
  if (!state.reference_ticks) return 1
  if (!guidedJointsReady(state)) return 2
  const mount = state.imu_mount
  if (state.imu_candidate || !mount || mount.length !== 4 || !mount.every(Number.isFinite) || Math.abs(mount.reduce((sum, x) => sum + x*x, 0) - 1) > 1e-6) return 3
  return 4
}
