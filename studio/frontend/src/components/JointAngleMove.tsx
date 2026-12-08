import { useId, useState } from 'react'
import { ArrowRight } from 'lucide-react'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Field, FieldLabel } from '@/components/ui/field'
import { jointMotionProblem } from '@/lib/commissioning'
import type { DebugSession } from '@/lib/session'
import { useFeedback } from './StudioUI'

interface JointAngleMoveProps {
  session: DebugSession
  index: number
  compact?: boolean
}
export function JointAngleMove({ session, index, compact = false }: JointAngleMoveProps) {
  const { state, fresh, run } = session
  const { act } = useFeedback()
  const inputId = useId()
  const [draft, setDraft] = useState<string | null>(null)
  if (!state) return null
  const joint = state.settings[index]
  const reading = state.readings.find(r => r.id === joint.id)
  const calibrated = joint.zero_ticks != null && (joint.direction === 1 || joint.direction === -1)
  const current = calibrated && reading?.ticks != null
    ? (reading.ticks - joint.zero_ticks!) * joint.direction! * 360 / 4096 : null
  const value = draft ?? (current == null ? '' : current.toFixed(2))
  const degrees = Number(value)
  const ticks = calibrated ? Math.round(joint.zero_ticks! + degrees * joint.direction! * 4096 / 360) : NaN
  const valid = value.trim() !== '' && Number.isFinite(degrees) && Number.isInteger(ticks)
    && ticks >= 0 && ticks <= 4095
  const problem = jointMotionProblem(state, fresh, joint.id)
  const disabled = !calibrated || !!problem
  return <form onSubmit={event => {
    event.preventDefault()
    if (!disabled && valid) void act(() => run('position', { id: joint.id, ticks }))
  }}>
    <Field orientation="horizontal" className="w-auto gap-1.5">
      <FieldLabel htmlFor={inputId} className="sr-only">{state.names[index]}目标角度</FieldLabel>
      <Input id={inputId} type="number" density="compact" step="any" className={compact ? 'w-18' : 'w-22'}
        aria-label={`${state.names[index]}目标角度`} value={value} disabled={disabled}
        onChange={event => setDraft(event.target.value)} />
      <span className="text-xs text-muted-foreground">°</span>
      <Button type="submit" aria-label={compact ? `${state.names[index]}前往目标角度` : undefined} size={compact ? "icon-xs" : "sm"} variant="outline" disabled={disabled || !valid}
        title={problem || (!calibrated ? '请先完成零位与方向标定' : undefined)}>{compact ? <ArrowRight /> : '前往'}</Button>
    </Field>
  </form>
}
