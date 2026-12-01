import test from 'node:test'
import assert from 'node:assert/strict'
import { skillEntries, quickSkillNames, skillRegistration } from '../src/lib/skills.ts'

test('current robot.skills omits empty built_in and yields a real empty library', () => {
  assert.deepEqual(skillEntries(JSON.parse('{"skills":[]}')), [])
})

test('listed and built-in skills both remain available', () => {
  const trained = { name: 'wave', overridden: true, duration: 2 }
  assert.deepEqual(skillEntries({ skills: [trained], built_in: ['sit_toggle'] }), [
    trained, { name: 'sit_toggle', overridden: false, duration: undefined },
  ])
})

test('configured defaults are not offered as runnable actions when policies are disabled', () => {
  const configured = { skills: [{ name: 'roulade', overridden: false }] }
  assert.deepEqual(quickSkillNames(configured, { enabled: false, skills: ['roulade'] }), [])
  assert.deepEqual(quickSkillNames(configured, { enabled: true, skills: [] }), [])
  assert.deepEqual(quickSkillNames(configured, { enabled: true, skills: ['roulade'] }), ['roulade'])
})

test('model registration preserves upstream seated entry poses and defaults legacy manifests standing', () => {
  const entry = { path: '/models/policy.onnx', manifest: {
    name: 'scoot', duration_s: 2.5, command: { idle: [0, 0, 0] },
  } }
  for (const [declared, expected] of [
    ['seated', 'seated'], [' SITTING ', 'seated'], ['standing', 'standing'],
    [undefined, 'standing'], ['standing, feet together', 'standing'],
  ]) {
    const params = skillRegistration({ ...entry, manifest: { ...entry.manifest, entry_pose: declared } })
    assert.equal(params.entry_pose, expected)
    assert.equal(params.name, 'scoot')
    assert.equal(params.path, entry.path)
    assert.equal(params.duration, 2.5)
  }
})
