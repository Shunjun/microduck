import test from 'node:test'
import assert from 'node:assert/strict'
import { mkdtempSync, rmSync } from 'node:fs'
import { resolve } from 'node:path'
import { pathToFileURL } from 'node:url'
import { buildSync } from 'esbuild'
import { createElement } from 'react'
import { renderToStaticMarkup } from 'react-dom/server'
import { anglesFromLimitDraft, limitDraftFromAngles, presetAngles } from '../src/lib/joint-limits.ts'

test('both endpoint controls remain rendered across joint changes, direction resets and incomplete drafts', async () => {
  const directory = mkdtempSync(resolve('.limit-fields-test-'))
  try {
    const output = resolve(directory, 'component.mjs')
    buildSync({ entryPoints: ['src/components/JointLimitFields.tsx'], outfile: output,
      bundle: true, platform: 'node', format: 'esm', jsx: 'automatic', packages: 'external',
      alias: { '@': resolve('src') }, logLevel: 'silent' })
    const { JointLimitFields } = await import(pathToFileURL(output).href)
    for (const jointId of [20, 21, 31, 34]) {
      for (const draft of [limitDraftFromAngles(presetAngles(0)), ['-', ''], [], Array(2)]) {
        const html = renderToStaticMarkup(createElement(JointLimitFields, {
          jointId, draft, ticks: [NaN, NaN], disabled: true,
          moveEnabled: [false, false], onChange() {}, onMove() {},
        }))
        assert.equal((html.match(/<input\b/g) ?? []).length, 2)
        assert.equal((html.match(/>移动到此<\/button>/g) ?? []).length, 2)
        for (const endpoint of [0, 1]) assert.ok(html.includes(`id="limit-${jointId}-${endpoint}"`))
      }
    }
  } finally { rmSync(directory, { recursive: true, force: true }) }
})

test('incomplete limit drafts always retain two concrete endpoints', () => {
  for (const draft of [[], Array(2), ['-']]) {
    const angles = anglesFromLimitDraft(draft)
    assert.equal(angles.length, 2)
    assert.deepEqual(Object.keys(angles), ['0', '1'])
    assert.ok(angles.every(Number.isNaN))
    assert.deepEqual(limitDraftFromAngles(angles), ['', ''])
  }
})
