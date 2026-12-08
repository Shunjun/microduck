import { useState } from 'react'
import { Check } from 'lucide-react'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Field } from '@/components/ui/field'
import { useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'

interface JointOutputLimitProps {
  session: DebugSession
  id: number
  label: string
  compact?: boolean
}
export function JointOutputLimit({ session, id, label, compact = false }: JointOutputLimitProps) {
  const { state, run } = session
  const { act } = useFeedback()
  const [draft, setDraft] = useState<string | null>(null)
  const ceiling = state?.joint_states.find(joint => joint.id === id)?.output_ceiling
  const value = draft ?? (ceiling == null ? '' : String(ceiling / 10))
  const ticks = Number(value) * 10
  const valid = value.trim() !== '' && Number.isFinite(ticks) && Math.abs(ticks - Math.round(ticks)) < 1e-6 && ticks >= 0 && ticks <= 1000
  const applied = state?.readings.find(reading => reading.id === id)?.output_limit
  return <form title={compact ? `当前输出上限 ${applied == null ? '—' : applied / 10 + '%'}；断电后重置` : undefined} className="flex flex-col gap-1" onSubmit={event => {
    event.preventDefault()
    if (valid && state?.active) void act(async () => {
      await run('output_limit', { id, limit: Math.round(ticks) })
      setDraft(null)
    }, '运行输出上限已设置')
  }}>
    <Field orientation="horizontal" className="w-auto gap-1">
      <Input aria-label={`${label}输出上限百分比`} type="number" density="compact" className={compact ? 'w-16' : 'w-20'}
        min={0} max={100} step={0.1} value={value} disabled={!state?.active}
        onChange={event => setDraft(event.target.value)} />
      <span>%</span>
      <Button type="submit" size={compact ? "icon-xs" : "sm"} variant="outline" aria-label={compact ? `确认${label}输出上限` : undefined} disabled={!state?.active || !valid}>{compact ? <Check /> : '设置'}</Button>
    </Field>
    {!compact && <small className="text-xs text-muted-foreground">当前 {applied == null ? '—' : (applied / 10).toFixed(1) + '%'} · 断电后重置</small>}
  </form>
}
