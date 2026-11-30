import { useEffect, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { Field, FieldGroup, FieldLabel, FieldSet, FieldLegend } from '@/components/ui/field'
import { Slider } from '@/components/ui/slider'
import { Separator } from '@/components/ui/separator'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import { Choice, Panel, Problem, useFeedback } from './StudioUI'
import { PoseView } from './PoseView'
import { labels, jointDisplayOrder, nextGuidedJoint } from '@/lib/motion'
import { demoDegrees, demoPose, observedDirection, referenceOffsetDegrees, validGuidedEndpoints, DIRECTION_MIN_TICKS } from '@/lib/commissioning'
import { POSITION_MIN_TICKS, POSITION_MAX_TICKS } from '@/lib/calibration'
import type { DebugSession } from '@/lib/session'

interface StepProps { session: DebugSession }
export function ReferenceCapture({ session }: StepProps) {
  const { state, busy, run, fresh } = session
  const { act, confirm } = useFeedback()
  return <div className="grid gap-4 lg:grid-cols-[1.15fr_1fr]">
    <div className="flex min-h-96"><PoseView angles={state?.reference} label="标准姿态 · 请照此摆放实物" /></div>
    <Panel title="先暂存标准零点" description="扶稳鸭子，按模型摆正并保持静止至少一秒。方向和限位将在下一步设置，无需提前填写。">
      <FieldGroup>
        <p className="text-sm text-muted-foreground">首次摆姿前，飞特舵机已将当前位置临时居中以腾出坐标余量，这不代表已完成零位标定。此处暂存标准姿态读数；确认方向后，再把模型零位写入舵机偏移。</p>
        <Button disabled={!state?.active || busy || !fresh || state.readings.filter(r => r.ticks != null && !r.error).length !== 15}
          onClick={async () => {
            if (await confirm('暂存当前标准零点？', '请确认实物与模型姿态一致且已经静止。重新采集会清除本次方向和限位标定，本轮修改将在最后完成标定时统一写入配置。'))
              await act(() => run('reference_capture'), '标准零点已暂存，可以逐关节确认方向与限位')
          }}>暂存当前姿态为零点</Button>
        {state?.reference_ticks && <Badge variant="secondary">15 个标准位置已暂存在本轮会话</Badge>}
        <small className="text-muted-foreground">尚未确认方向与限位时，只允许跟随手动摆姿，不开放目标位置和归位运动。</small>
      </FieldGroup>
    </Panel>
  </div>
}

type Stage = 'positive' | 'negative' | 'limits'
interface Measurements { direction?: 1 | -1; start?: number; positive?: number; negative?: number; first?: number; second?: number }
interface SimulatedJointProps { session: DebugSession; id: number; reference: number }
function SimulatedJoint({ session, id, reference }: SimulatedJointProps) {
  const { state, busy, run } = session
  const [draft, setDraft] = useState<number | null>(null)
  const { act } = useFeedback()
  if (!state?.simulated) return null
  const ticks = state.readings.find(r => r.id === id)?.ticks ?? reference
  const min = Math.max(POSITION_MIN_TICKS, reference - 256), max = Math.min(POSITION_MAX_TICKS, reference + 256)
  const disabled = !state.active || busy
  async function move(value: number) {
    await act(() => run('simulate_position', { id, ticks: Math.max(min, Math.min(max, Math.round(value))) }))
    setDraft(null)
  }
  return <FieldGroup className="gap-3 rounded-xl border p-3">
    <Field>
      <FieldLabel id="simulated-joint-position">模拟编码器位置 <output>{draft ?? ticks}</output></FieldLabel>
      <Slider aria-labelledby="simulated-joint-position" min={min} max={max} step={1} value={[draft ?? ticks]}
        disabled={disabled} onValueChange={values => setDraft(values[0])} onValueCommit={values => void move(values[0])} />
    </Field>
    <div className="flex flex-wrap gap-2">
      <Button size="sm" variant="outline" disabled={disabled} onClick={() => void move(ticks-8)}>−8 刻度</Button>
      <Button size="sm" variant="outline" disabled={disabled} onClick={() => void move(reference)}>回标准位</Button>
      <Button size="sm" variant="outline" disabled={disabled} onClick={() => void move(ticks+8)}>+8 刻度</Button>
    </div>
    <small className="text-xs text-muted-foreground">仅修改假硬件回读，可用于记录方向与限位；不连接实机，不模拟受力。</small>
  </FieldGroup>
}
export function JointGuide({ session }: StepProps) {
  const { state, busy, fresh, run } = session
  const { act } = useFeedback()
  const [index, setIndex] = useState<number>(() => jointDisplayOrder.find(i => state && !state.joint_calibrated[i]) ?? jointDisplayOrder[0])
  const [stage, setStage] = useState<Stage>('positive')
  const [measurements, setMeasurements] = useState<Record<number, Measurements>>({})
  const [fraction, setFraction] = useState(0)
  const referenceKey = state?.reference_ticks?.join(',') ?? ''
  useEffect(() => { setMeasurements({}); setStage('positive') }, [referenceKey])
  useEffect(() => {
    setStage('positive')
    setFraction(0)
  }, [index])
  useEffect(() => {
    let frame = 0
    const start = performance.now()
    function animate(now: number) {
      // Demonstrate only in the browser. Pause near the extreme before returning.
      const wave = (1 - Math.cos(((now - start) % 3200) / 3200 * Math.PI * 2)) / 2
      setFraction(stage === 'positive' ? wave : stage === 'negative' ? -wave : 0)
      frame = requestAnimationFrame(animate)
    }
    if (stage !== 'limits') frame = requestAnimationFrame(animate)
    else setFraction(0)
    return () => cancelAnimationFrame(frame)
  }, [index, stage])
  if (!state?.reference_ticks) return <Panel title="请先暂存标准零点"><p>返回上一步，先采集完整的标准姿态。</p></Panel>
  const joint = state.settings[index]
  const reading = state.readings.find(r => r.id === joint.id)
  const points = measurements[joint.id] ?? {}
  const reference = state.reference_ticks[index]
  const sign = points.direction ?? (points.start != null ? observedDirection(points.start, points.positive, points.negative) : joint.direction)
  const offset = referenceOffsetDegrees(reading?.ticks, reference, sign ?? joint.direction)
  const disabled = busy || !state.active || !fresh || reading?.ticks == null || !!reading.error
  const update = (point: Partial<Measurements>) => setMeasurements(old => ({ ...old, [joint.id]: { ...old[joint.id], ...point } }))
  const endpoints = points.first != null && points.second != null ? [Math.min(points.first, points.second), Math.max(points.first, points.second)] : null
  const validEndpoints = validGuidedEndpoints(points.first, points.second, reference)
  const direction = sign ?? joint.direction
  const directionText = direction === 1 ? '正向' : direction === -1 ? '反向' : '待采集'
  return <div className="grid gap-4 lg:grid-cols-[1.15fr_1fr]">
    <div className="flex min-h-[420px] flex-col gap-2">
      <PoseView angles={demoPose(state.reference, index, fraction)} selectedJoint={index}
        rotationDirection={stage === 'positive' ? 1 : stage === 'negative' ? -1 : 0}
        label={`${labels[index]} · ${stage === 'positive' ? '正向演示' : stage === 'negative' ? '反向演示' : '标准姿态参照'}`} />
      <small className="text-center text-xs text-muted-foreground">模型偏转 {fraction >= 0 ? '+' : ''}{(fraction * demoDegrees(index)).toFixed(1)}°{stage !== 'limits' && ' · 箭头为本步旋转方向'} · 仅网页演示，不驱动实物</small>
    </div>
    <Panel title="逐关节确认" description="按嘴部、头颈、左腿依次标定。右腿方向与限位由左腿镜像生成，无需重复操作；需要时可单独选择修正。">
      <FieldGroup>
        <Choice label="当前关节" value={String(index)} onChange={v => setIndex(Number(v))}
          options={jointDisplayOrder.map(i => [String(i), `${labels[i]} / ID ${state.settings[i].id}${state.joint_calibrated[i] ? ' · 已暂存' : ''}${state.mirrored[i] ? '（镜像）' : ''}`])} />
        <div className="rounded-xl border p-3">
          <p className="text-sm">当前位置 <span className="font-mono tabular-nums">{reading?.ticks ?? '—'}</span></p>
          <small className="block text-xs text-muted-foreground">{offset == null ? '方向待确认；请先观察模型正、反向演示' : `${offset >= 0 ? '+' : ''}${offset.toFixed(2)}° · 相对标准零点`}</small>
        </div>
        <SimulatedJoint key={joint.id} session={session} id={joint.id} reference={reference} />
        <FieldSet className="gap-2 rounded-xl border p-3">
          <FieldLegend variant="label">舵机方向</FieldLegend>
          <div className="flex items-center gap-3">
            <ToggleGroup type="single" variant="outline" size="sm" spacing={0} aria-label="舵机方向"
              value={sign == null ? '' : String(sign)} disabled={busy || !state.active}
              onValueChange={value => {
                if (value !== '1' && value !== '-1') return
                update({ direction: value === '1' ? 1 : -1, start: undefined, positive: undefined, negative: undefined })
              }}>
              <ToggleGroupItem value="1">正向</ToggleGroupItem>
              <ToggleGroupItem value="-1">反向</ToggleGroupItem>
            </ToggleGroup>
            {sign == null && <span className="text-xs text-muted-foreground">待确认</span>}
          </div>
          <h3 id="direction-sampling-title" className="mt-2 text-sm font-medium">采样识别</h3>
          <div className="flex flex-wrap items-center gap-2" role="group" aria-labelledby="direction-sampling-title" aria-describedby="direction-sampling-help">
            <ToggleGroup type="single" variant="outline" size="sm" spacing={0} aria-label="采样演示方向"
              value={stage === 'limits' ? '' : stage} onValueChange={value => {
                if (value === 'positive' || value === 'negative') setStage(value)
              }}>
              <ToggleGroupItem value="positive">正向采样</ToggleGroupItem>
              <ToggleGroupItem value="negative">反向采样</ToggleGroupItem>
            </ToggleGroup>
            <Separator orientation="vertical" className="mx-1 h-6" />
            <Button size="sm" variant="outline" disabled={disabled} onClick={() => {
              if (stage === 'limits') setStage('positive')
              update({ direction: undefined, start: reading!.ticks!, positive: undefined, negative: undefined, first: undefined, second: undefined })
            }}>{points.start == null ? '记录起点' : '重记起点'}</Button>
            <Button size="sm" disabled={disabled || points.start == null || stage === 'limits'} onClick={() => {
              if (reading?.ticks == null || points.start == null) return
              if (Math.abs(reading.ticks-points.start) < DIRECTION_MIN_TICKS) {
                void act(async () => { throw Error('位移太小，请沿图示方向安全轻转至少 8 刻度（约 0.70°），无需回零。') }); return
              }
              const positive = stage === 'positive' ? reading.ticks : points.positive
              const negative = stage === 'negative' ? reading.ticks : points.negative
              const observed = observedDirection(points.start, positive, negative)
              if (observed == null) {
                void act(async () => { throw Error('此次采样与已记录的方向矛盾，请重记起点后按箭头方向重新记录。') }); return
              }
              update({ direction: observed === 1 ? 1 : -1, positive, negative }); setStage('limits')
            }}>记录终点</Button>
          </div>
          <p id="direction-sampling-help" className="text-xs leading-relaxed text-muted-foreground">先选演示方向 → 记录起点 → 沿模型箭头轻转 → 记录终点，自动填写上方舵机方向。已知方向可直接在上方选择，无需采样。无需回零，至少移动 8 刻度（约 0.70°），接近限位可换另一侧。</p>
          <small className="text-xs text-muted-foreground" aria-live="polite">
            {stage === 'limits' && sign != null ? `已确认：${directionText}` : points.start != null ? `已记录起点：${points.start} 刻度` : '尚未记录起点'}
          </small>
        </FieldSet>
        <FieldSet className="rounded-xl border p-4">
          <FieldLegend variant="label">安全限位</FieldLegend>
          <p className="text-sm">分别摆到两端的安全位置并记录。不要强行顶住机械止挡。</p>
          <div className="grid grid-cols-2 gap-3">
            {(['first', 'second'] as const).map((key, i) => <div key={key} className="flex flex-col gap-1">
              <Button variant="outline" disabled={disabled} onClick={() => { setStage('limits'); update({ [key]: reading!.ticks! }) }}>记录第 {i + 1} 个限位</Button>
              <small className="text-xs text-muted-foreground">{points[key] ?? '未记录'}{points[key] != null && <span className="block">{referenceOffsetDegrees(points[key], reference, sign)?.toFixed(2)}°</span>}</small>
            </div>)}
          </div>
          {endpoints && !validEndpoints && <Problem>两端限位须包含标准零位，且不能相同；无需包含之前的方向采样位置。</Problem>}
        </FieldSet>
          <Button disabled={disabled || sign == null || !validEndpoints} onClick={async () => {
            if (sign == null || !endpoints) return
            if (await act(() => run('joint_calibration', { id: joint.id, direction: sign, direction_start_ticks: points.start, positive_ticks: points.positive,
              negative_ticks: points.negative, min_ticks: endpoints[0], max_ticks: endpoints[1], mirror: index < 5 }),
              index < 5 ? '关节已暂存，并生成对称右腿配置' : '关节方向与限位已暂存')) {
              setStage('positive')
              const next = nextGuidedJoint(index)
              if (next != null) setIndex(next)
              else if (index === 4) setStage('limits')
            }
          }}>暂存本关节{index < 5 ? '并映射右腿' : ''}</Button>
        {index < 5 && <small className="text-xs text-muted-foreground">镜像假设左右舵机型号及安装轴方向一致，使用右腿自身标准位置生成角度范围。右腿镜像项可单独重新标定。</small>}
        {index === 4 && state.joint_calibrated.slice(0, 5).every(Boolean) && <Badge variant="secondary">左腿已完成，右腿已镜像生成，可点击下一步</Badge>}
        {state.mirrored[index] && <Badge variant="secondary">由左腿镜像生成 · 尚非独立方向实测</Badge>}
        <Problem>{reading?.error}</Problem>
      </FieldGroup>
    </Panel>
  </div>
}
