import type { Entry, Skills } from './model'

export function skillRegistration(entry: Entry) {
  const m = entry.manifest
  //Compatible: match upstream EntryPose::from_manifest, including legacy defaults.
  const pose = m.entry_pose?.trim().toLowerCase()
  return {
    name: m.name,
    path: entry.path,
    duration: m.duration_s,
    command: [0, 0, 0],
    unwind: m.command.idle,
    unwind_s: m.unwind_s,
    chain: m.chain,
    action_scale: m.action_scale,
    entry_pose: pose === 'seated' || pose === 'sitting' ? 'seated' : 'standing',
  }
}

export function skillEntries(result: Skills): Skills['skills'] {
  // robot.skills deliberately omits built_in when that list is empty.
  return [
    ...result.skills,
    ...(result.built_in ?? []).map((name) => ({ name, overridden: false, duration: undefined })),
  ]
}

export interface SkillAvailability {
  enabled: boolean
  skills?: string[]
}

export function quickSkillNames(result: Skills, policies: SkillAvailability): string[] {
  if (!policies.enabled) return []
  const names = new Set([...(policies.skills ?? []), ...(result.built_in ?? [])])
  return skillEntries(result).filter((skill) => names.has(skill.name)).map((skill) => skill.name)
}
