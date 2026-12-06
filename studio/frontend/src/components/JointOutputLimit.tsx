import { useState } from 'react'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Field } from '@/components/ui/field'
import { useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'

interface JointOutputLimitProps {
  session: DebugSession
  id: number
  label: string
}
export function JointOutputLimit({ session, id, label }: JointOutputLimitProps) {
  const { state, busy, run } = session
  const { act } = useFeedback()
  const [draft, setDraft] = useState<string | null>(null)
  const ceiling = state?.joint_states.find(joint => joint.id === id)?.output_ceiling
  const value = draft ?? (ceiling == null ? '' : String(ceiling / 10))
  const ticks = Number(value) * 10
  const valid = value.trim() !== '' && Number.isFinite(ticks) && Math.abs(ticks - Math.round(ticks)) < 1e-6 && ticks >= 0 && ticks <= 1000
  const applied = state?.readings.find(reading => reading.id === id)?.output_limit
  return <form className="flex flex-col gap-1" onSubmit={event => {
    event.preventDefault()
    if (valid && state?.active && !busy) void act(async () => {
      await run('output_limit', { id, limit: Math.round(ticks) })
      setDraft(null)
    }, '运行输出上限已设置')
  }}>
    <Field orientation="horizontal" className="w-auto">
      <Input aria-label={`${label}输出上限百分比`} type="number" density="compact" className="w-20"
        min={0} max={100} step={0.1} value={value} disabled={!state?.active || busy}
        onChange={event => setDraft(event.target.value)} />
      <span>%</span>
      <Button type="submit" size="sm" variant="outline" disabled={!state?.active || busy || !valid}>设置</Button>
    </Field>
    <small className="text-xs text-muted-foreground">当前 {applied == null ? '—' : (applied / 10).toFixed(1) + '%'} · 断电后重置</small>
  </form>
}
