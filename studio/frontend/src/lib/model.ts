export interface Hardware {
  active_driver: string
  configured_driver: string
  restart_required: boolean
  configured_port: string
  effective_port: string
  port_override: boolean
  ports: { path: string; accessible: boolean }[]
  normal_p: number
  limp_p: number
  bus_status: string
  bus_error: string | null
  calibration_required: boolean
  calibration_error: string | null
}

export interface Joint {
  id: number
  direction: number | null
  min_ticks: number | null
  max_ticks: number | null
  zero_ticks: number | null
  offset_ticks?: number | null
}

export interface Reading {
  id: number
  ticks: number | null
  offset_ticks?: number | null
  p: number | null
  output_limit: number | null
  voltage: number | null
  temperature: number | null
  torque: boolean | null
  current_raw: number | null
  load_raw: number | null
  error: string | null
}

export interface JointState {
  id: number
  mode: 'off' | 'hold' | 'moving'
  target_ticks: number | null
  output_ceiling: number | null
}

export interface ZeroOffsetJoint {
  id: number
  start_ticks: number
  hardware_offset: number
  initial_offset: number
  candidate_offset: number
  target_ticks: number
}

export interface DebugState {
  zero_offset_editor: ZeroOffsetJoint[] | null
  joint_states: JointState[]
  calibration_checkpoint: boolean
  reference_prepared: boolean
  imu_calibration: { upright: boolean; forward: boolean; left: boolean; complete: boolean }
  calibration_temporary: boolean
  active: boolean
  simulated: boolean
  mode: 'off' | 'hold'
  p: number
  debug_output_limit: number
  reference_ticks: number[] | null
  joint_calibrated: boolean[]
  mirrored: boolean[]
  names: string[]
  reference: number[]
  settings: Joint[]
  readings: Reading[]
  candidate: Joint[] | null
  sampled_ms: number
  error: string | null
  saved: string | null
  moving: boolean
  imu: { gyro: number[] } | null
  imu_error: string | null
  imu_mount: number[] | null
  imu_candidate: number[] | null
  speed_rad_s_per_unit?: number | null
  current_ma_per_unit?: number | null
  calibration_required: boolean
  calibration_error: string | null
}

export interface Frame {
  joints: number[]
  imu?: { quat: number[] }
  policy: string
  move: { source?: string; limited_by: string[] }
  safety: { fallen: boolean; picked_up: boolean; limp: boolean }
}

export interface Health {
  healthy: boolean
  reason?: string | null
  degraded?: boolean
  battery?: { percent: number; volts: number }
  imu?: { ready: boolean; missing: boolean; consecutive_stale_blocks: number }
}

export interface Manifest {
  name: string
  description?: string
  entry_pose?: string
  kind: string
  duration_s?: number | null
  slot?: string
  command: { idle: unknown; encoding?: string }
  unwind_s?: number
  chain?: unknown
  action_scale?: unknown
  [key: string]: unknown
}
export interface Entry {
  alias?: string
  favorite?: boolean
  id: string
  path: string
  bytes: number
  manifest: Manifest
}
export interface Skills {
  skills: { name: string; path?: string; duration?: number; overridden: boolean }[]
  built_in?: string[]
}
export interface Policy {
  available: boolean
  slot: string
  path: string | null
  overridden?: boolean
  error?: string
}

export interface Policies { change_error?: string | null; enabled: boolean; control_enabled?: boolean; skills?: string[]; slots: Policy[]; sitting?: boolean; homed?: boolean }
