import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import { useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'
import { jointLimits } from '@/lib/calibration'
import { jointMotionProblem } from '@/lib/commissioning'

interface JointModeControlProps {
  session: DebugSession
  id: number
  label: string
}
const modes = { off: '卸力', hold: '保持', follow: '跟随' } as const
export function JointModeControl({ session, id, label }: JointModeControlProps) {
  const { state, busy, run } = session
  const { act } = useFeedback()
  const joint = state?.joint_states.find(joint => joint.id === id)
  const settings = state?.settings.find(joint => joint.id === id)
  const unprepared = state?.calibration_required && !state.reference_ticks && !state.reference_prepared
  const disabled = !state?.active || busy || !joint
  const index = state?.settings.findIndex(setting => setting.id === id) ?? -1
  const capturedZero = state?.reference.every(angle => Math.abs(angle) < 1e-9)
    ? state.reference_ticks?.[index] : null
  const zero = settings?.zero_ticks ?? capturedZero
  const zeroProblem = !state ? '等待读取关节状态' : jointMotionProblem(state, session.fresh, id)
  const zeroReady = Number.isInteger(zero) && zero! >= 0 && zero! <= 4095
  function change(mode: keyof typeof modes) {
    return act(() => run('joint_mode', { id, mode }))
  }
  if (!joint) return <Badge variant="outline">等待读取关节状态</Badge>
  return <div className="flex flex-wrap items-center gap-2">
    {joint.mode === 'moving' ? <div className="flex items-center gap-2">
      <Badge variant="secondary">移动中 · {joint.target_ticks ?? '—'}</Badge>
      <Button size="sm" variant="outline" disabled={disabled} onClick={() => void change('off')} aria-label={`${label}卸力`}>卸力</Button>
    </div> : <ToggleGroup aria-label={`${label}运行模式`} type="single" variant="outline" size="sm" spacing={0}
      disabled={disabled} value={joint.mode} onValueChange={mode => {
        if (mode === 'off' || mode === 'hold' || mode === 'follow') void change(mode)
      }}>
      {Object.entries(modes).map(([mode, text]) => <ToggleGroupItem key={mode} value={mode}
        disabled={mode !== 'off' && (unprepared || (mode === 'hold' && (!settings || !jointLimits(settings))))}>{text}</ToggleGroupItem>)}
    </ToggleGroup>}
    <Button size="sm" variant="outline" disabled={disabled || !!zeroProblem || !zeroReady}
      title={zeroProblem || (!zeroReady ? '请先标定该关节零位' : undefined)}
      aria-label={`${label}回到0位`}
      onClick={() => void act(() => run('position', { id, ticks: zero }), `${label}回零请求已发送`)}>回到 0 位</Button>
  </div>
}
