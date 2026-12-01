// UI defaults from microduck_rl robot/microduck/robot_walk.xml, radians converted
// to degrees. Mouth follows duck-control::model::MOUTH_CLOSED/OPEN (not a policy joint).
// These are editable drafts, not measurements or permission to move the hardware.
const presets: readonly (readonly [number, number])[] = [
  [-25, 30], [-22, 22], [-90, 90], [-90, 90], [-90, 90],
  [-90, 60], [-90, 90], [-170, 170], [-25, 25], [-5, 30],
  [-30, 25], [-22, 22], [-90, 90], [-90, 90], [-90, 90],
]
export function presetAngles(index: number): [number, number] {
  const range = presets[index]
  if (!range) throw Error('未知关节')
  return [...range]
}
export const angleForTicks = (ticks: number, reference: number, referenceDegrees: number, direction: number) =>
  referenceDegrees + (ticks - reference) * direction * 360 / 4096
export const ticksForAngle = (angle: number, reference: number, referenceDegrees: number, direction: number) =>
  Math.round(reference + (angle - referenceDegrees) * direction * 4096 / 360)
export function captureLimit(limits: [number, number], degrees: number, referenceDegrees = 0): [number, number] {
  if (!Number.isFinite(degrees)) throw Error('当前关节读数无效')
  if (Math.abs(degrees - referenceDegrees) < 360 / 4096) throw Error('当前位置接近标准零位，请移到要记录的限位端再试')
  return degrees < referenceDegrees ? [degrees, limits[1]] : [limits[0], degrees]
}
