import { Button } from '@/components/ui/button'
import { Field, FieldLabel } from '@/components/ui/field'
import { Input } from '@/components/ui/input'

interface JointLimitFieldsProps {
  jointId: number
  draft: [string, string]
  ticks: [number, number]
  disabled: boolean
  moveEnabled: [boolean, boolean]
  onChange: (endpoint: 0 | 1, value: string) => void
  onMove: (endpoint: 0 | 1) => void
}

const endpoints = [0, 1] as const

export function JointLimitFields({ jointId, draft, ticks, disabled, moveEnabled, onChange, onMove }: JointLimitFieldsProps) {
  return <div className="grid min-w-0 shrink-0 grid-cols-2 items-start gap-3" data-joint-limit-fields>
    {endpoints.map(endpoint => {
      const label = endpoint === 0 ? '负向限位' : '正向限位'
      const id = `limit-${jointId}-${endpoint}`
      return <Field key={endpoint} className="min-w-0">
        <FieldLabel htmlFor={id}>{label}（°）</FieldLabel>
        <div className="flex min-w-0 flex-wrap items-center gap-2">
          <Input id={id} type="text" inputMode="decimal" density="compact" className="min-w-16 flex-1 basis-16"
            value={draft[endpoint] ?? ''} disabled={disabled} onChange={event => onChange(endpoint, event.target.value)} />
          <Button size="sm" variant="outline" className="shrink-0" disabled={disabled || !moveEnabled[endpoint]}
            aria-label={`移动到${endpoint === 0 ? '负向' : '正向'}限位位置`} onClick={() => onMove(endpoint)}>移动到此</Button>
        </div>
        <small className="text-xs text-muted-foreground">{Number.isFinite(ticks[endpoint]) ? `${ticks[endpoint]} 刻度` : '请输入角度'}</small>
      </Field>
    })}
  </div>
}
