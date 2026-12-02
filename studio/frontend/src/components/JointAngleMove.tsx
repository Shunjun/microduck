import { useId, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Field, FieldLabel } from '@/components/ui/field'
import { jointMotionProblem } from '@/lib/commissioning'
import type { DebugSession } from '@/lib/session'
import { useFeedback } from './StudioUI'

interface JointAngleMoveProps {
  session: DebugSession
  index: number
}
export function JointAngleMove({ session, index }: JointAngleMoveProps) {
  const { state, busy, fresh, run } = session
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
    && ticks >= 0 && ticks <= 4095 && joint.min_ticks != null && joint.max_ticks != null
    && ticks >= joint.min_ticks && ticks <= joint.max_ticks
  const problem = jointMotionProblem(state, fresh, joint.id)
  const disabled = busy || !calibrated || !!problem
  return <form onSubmit={event => {
    event.preventDefault()
    if (!disabled && valid) void act(() => run('position', { id: joint.id, ticks }))
  }}>
    <Field orientation="horizontal" className="w-auto gap-1.5">
      <FieldLabel htmlFor={inputId} className="sr-only">{state.names[index]}目标角度</FieldLabel>
      <Input id={inputId} type="number" density="compact" step="any" className="w-22"
        aria-label={`${state.names[index]}目标角度`} value={value} disabled={disabled}
        onChange={event => setDraft(event.target.value)} />
      <span className="text-xs text-muted-foreground">°</span>
      <Button type="submit" size="sm" variant="outline" disabled={disabled || !valid}
        title={problem || (!calibrated ? '请先完成零位与方向标定' : undefined)}>前往</Button>
    </Field>
  </form>
}
