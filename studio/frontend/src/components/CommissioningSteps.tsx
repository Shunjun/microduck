import { useEffect, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { Field, FieldGroup, FieldLabel, FieldSet, FieldLegend } from '@/components/ui/field'
import { Slider } from '@/components/ui/slider'
import { Input } from '@/components/ui/input'
import { angleForTicks, ticksForAngle, presetAngles, captureLimit } from '@/lib/joint-limits'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import { Choice, Panel, Problem, useFeedback } from './StudioUI'
import { PoseView } from './PoseView'
import { JointModeControl } from './JointModeControl'
import { labels, jointDisplayOrder, nextGuidedJoint } from '@/lib/motion'
import { demoDegrees, demoPose, standardEncoderDirection, installationDirection, encoderDirection, directionDemoSign, beginDirectionCalibration, confirmDirectionCalibration, referenceOffsetDegrees, validGuidedEndpoints, limitMoveRequest, type DirectionCalibration } from '@/lib/commissioning'
import { POSITION_MIN_TICKS, POSITION_MAX_TICKS } from '@/lib/calibration'
import type { DebugSession } from '@/lib/session'

interface StepProps { session: DebugSession; driver?: string }
interface ReferenceCaptureProps extends StepProps { started?: boolean; start?: () => void }
export function ReferenceCapture({ session, driver = 'feetech1910', started = true, start }: ReferenceCaptureProps) {
  const { state, busy, run, fresh } = session
  const { act, confirm } = useFeedback()
  const xl330 = driver === 'xl330'
  const zeroPose = Array.from({ length: 15 }, () => 0)
  //Compatible: existing checkpoints retain their original standing-pose reference.
  const standingCheckpoint = !!state?.reference_ticks && state.reference.some(angle => Math.abs(angle) > 1e-6)
  return <div className="grid gap-4 lg:grid-cols-[1.15fr_1fr]">
    <div className="flex min-h-96"><PoseView angles={zeroPose} label="模型全关节 0° · 请照此摆放实物" /></div>
    <Panel title={xl330 ? 'XL330 使用预设零位' : '设置模型零位'} description={xl330 ? '无需在此校准零位，可直接点击下一步。方向和限位仍可在下一步修改。' : '扶稳鸭子，按左侧全关节 0° 的模型摆放，保持静止至少一秒。这不是 RL 标准站姿。'}>
      <FieldGroup>
        <p className="text-sm text-muted-foreground">{xl330 ? '沿用原版的固定零位及膝盖偏移，本步骤不修改舵机偏移。' : '当前姿态对应各关节的模型 0°；脖子与头部的 +20°、腿部预设角度留给标准站姿。完成标定后可用顶部“回到标准站姿”前往站姿。'}</p>
        {!xl330 && !started && <Button disabled={!state || busy} onClick={start}>开始标定</Button>}
        {(xl330 || started) && <>
        <Button disabled={xl330 || !state?.active || busy || !fresh || state.readings.filter(r => r.ticks != null && !r.error).length !== 15}
          onClick={async () => {
            if (await confirm('将当前全 0° 姿态设为模型零位？', '请确认实物与左侧全关节 0° 模型一致且已经静止。重新采集会清除本次方向和限位标定。此步骤会保存至设备检查点，完成标定时统一写入舵机。'))
              await act(() => run('zero_reference_capture'), '模型零位进度已保存，可以逐关节确认方向与限位')
          }}>暂存当前姿态为零点</Button>
        {!xl330 && state?.reference_ticks && <Badge variant="secondary">{standingCheckpoint ? '旧版标准站姿进度已保留' : '15 个零位参照位置已保存至设备检查点'}</Badge>}
        {standingCheckpoint && <p className="text-sm text-primary">已有进度仍按原标准站姿计算；如要改用模型全 0°，请按图重新摆放并采集，原方向与限位进度将清除。</p>}
        <small className="text-muted-foreground">尚未确认方向与限位时，只允许跟随手动摆姿，不开放目标位置和归位运动。</small>
        </>}
        {!xl330 && !started && <small className="text-muted-foreground">扶稳鸭子后点击开始：准备临时中位并启用柔顺跟随。进入页面不会改变关节输出。</small>}
      </FieldGroup>
    </Panel>
  </div>
}

type Stage = 'direction' | 'limits'
interface Measurements { direction?: 1 | -1; limits?: [number, number] }
interface SimulatedJointProps { session: DebugSession; id: number; reference: number }
function SimulatedJoint({ session, id, reference }: SimulatedJointProps) {
  const { state, busy, run } = session
  const [draft, setDraft] = useState<number | null>(null)
  const { act } = useFeedback()
  if (!state?.simulated) return null
  const ticks = state.readings.find(r => r.id === id)?.ticks ?? reference
  const min = Math.max(POSITION_MIN_TICKS, reference - 2048), max = Math.min(POSITION_MAX_TICKS, reference + 2048)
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
export function JointGuide({ session, driver = 'feetech1910' }: StepProps) {
  const { state, busy, fresh, run } = session
  const { act } = useFeedback()
  const [index, setIndex] = useState<number>(() => jointDisplayOrder.find(i => state && !state.joint_calibrated[i]) ?? jointDisplayOrder[0])
  const [stage, setStage] = useState<Stage>('direction')
  const [measurements, setMeasurements] = useState<Record<number, Measurements>>({})
  const [fraction, setFraction] = useState(0)
  const [sampling, setSampling] = useState<DirectionCalibration | null>(null)
  const referenceKey = state?.reference_ticks?.join(',') ?? ''
  useEffect(() => { setMeasurements({}); setStage('direction'); setSampling(null) }, [referenceKey])
  useEffect(() => {
    setStage('direction')
    setFraction(0)
    setSampling(null)
  }, [index])
  useEffect(() => {
    let frame = 0
    const start = performance.now()
    function animate(now: number) {
      // During sampling, show only the signed movement the user must reproduce.
      // Returning animation would contradict the fixed signed direction sample.
      if (sampling) {
        const progress = Math.min((now - start) / 1000, 1)
        setFraction(stage === 'direction' ? progress * directionDemoSign(index) : 0)
        if (progress < 1) frame = requestAnimationFrame(animate)
        return
      }
      // Idle preview only; no sample is being measured during its return leg.
      const wave = (1 - Math.cos(((now - start) % 3200) / 3200 * Math.PI * 2)) / 2
      setFraction(stage === 'direction' ? wave * directionDemoSign(index) : 0)
      frame = requestAnimationFrame(animate)
    }
    if (stage !== 'limits') frame = requestAnimationFrame(animate)
    else setFraction(0)
    return () => cancelAnimationFrame(frame)
  }, [index, stage, sampling])
  useEffect(() => {
    if (!sampling) return
    function cancelOtherAction(event: MouseEvent) {
      const target = event.target
      if (!(target instanceof Element)) return
      const button = target.closest('button, [role="button"], [role="combobox"], input, select')
      if (button && !button.hasAttribute('data-direction-calibration')) setSampling(null)
    }
    document.addEventListener('click', cancelOtherAction, true)
    return () => document.removeEventListener('click', cancelOtherAction, true)
  }, [sampling])
  const sampledReading = state?.readings.find(r => r.id === sampling?.jointId)
  useEffect(() => {
    if (!state?.active || !fresh || sampledReading?.ticks == null || sampledReading.error) setSampling(null)
  }, [state?.active, fresh, sampledReading?.ticks, sampledReading?.error])
  if (!state || (!state.reference_ticks && driver !== 'xl330')) return <Panel title="请先暂存模型零位"><p>返回上一步，先采集完整的零位姿态。</p></Panel>
  const joint = state.settings[index]
  const reading = state.readings.find(r => r.id === joint.id)
  const points = measurements[joint.id] ?? {}
  const referenceDegrees = state.reference[index] * 180 / Math.PI
  const reference = state.reference_ticks?.[index] ?? Math.round(2048 + state.reference[index] * 4096 / (2 * Math.PI))
  const sign = points.direction ?? joint.direction ?? standardEncoderDirection(driver, joint.id)
  const installation = installationDirection(sign, driver, joint.id)
  const offset = reading?.ticks == null ? null : angleForTicks(reading.ticks, reference, referenceDegrees, sign)
  const jointState = state.joint_states.find(item => item.id === joint.id)
  const disabled = busy || jointState?.mode === 'moving' || !state.active || !fresh || reading?.ticks == null || !!reading.error
  const update = (point: Partial<Measurements>) => setMeasurements(old => ({ ...old, [joint.id]: { ...old[joint.id], ...point } }))
  const savedLimits: [number, number] | null = state.joint_calibrated[index] && joint.min_ticks != null && joint.max_ticks != null
    ? [angleForTicks(joint.min_ticks, reference, referenceDegrees, sign), angleForTicks(joint.max_ticks, reference, referenceDegrees, sign)].sort((a, b) => a - b) as [number, number] : null
  const limits = points.limits ?? (points.direction == null ? savedLimits : null) ?? presetAngles(index)
  const endpoints = limits.map(angle => ticksForAngle(angle, reference, referenceDegrees, sign)).sort((a, b) => a - b)
  const validEndpoints = limits.every(Number.isFinite) && limits[0] < limits[1] && validGuidedEndpoints(endpoints[0], endpoints[1], reference)
  const moveTargets = limits.map(angle => {
    try {
      return limitMoveRequest({ state, fresh, id: joint.id, ticks: ticksForAngle(angle, reference, referenceDegrees, sign), endpoints, reference, validEndpoints })
    } catch { return null }
  })
  return <div className="grid gap-4 lg:grid-cols-[1.15fr_1fr]">
    <div className="flex min-h-[420px] flex-col gap-2">
      <PoseView angles={demoPose(state.reference, index, fraction)} selectedJoint={index} focusSelected
        rotationDirection={stage === 'direction' ? directionDemoSign(index) : 0}
        label={`${labels[index]} · ${stage === 'direction' ? '方向校准演示' : '标准姿态参照'}`} />
      <small className="text-center text-xs text-muted-foreground">模型偏转 {fraction >= 0 ? '+' : ''}{(fraction * demoDegrees(index)).toFixed(1)}°{stage !== 'limits' && (sampling ? ' · 校准演示单向旋转后保持' : ' · 点击校准后跟随单向演示')} · 仅网页演示，不驱动实物</small>
    </div>
    <Panel title="逐关节确认" description="按嘴部、头颈、左腿依次标定。右腿方向与限位由左腿镜像生成，无需重复操作；需要时可单独选择修正。">
      <FieldGroup>
        <Choice label="当前关节" value={String(index)} onChange={v => setIndex(Number(v))}
          options={jointDisplayOrder.map(i => [String(i), `${labels[i]} / ID ${state.settings[i].id}${state.joint_calibrated[i] ? ' · 已暂存' : ''}${state.mirrored[i] ? '（镜像）' : ''}`])} />
        <div className="rounded-xl border p-3">
          <p className="text-sm">当前位置 <span className="font-mono tabular-nums">{reading?.ticks ?? '—'}</span></p>
          <small className="block text-xs text-muted-foreground">{offset == null ? '方向待确认；请先观察模型正、反向演示' : `${offset >= 0 ? '+' : ''}${offset.toFixed(2)}° · 模型关节坐标`}</small>
        </div>
        <JointModeControl session={session} id={joint.id} label={labels[index]} />
        <SimulatedJoint key={joint.id} session={session} id={joint.id} reference={reference} />
        <FieldSet className="gap-2 rounded-xl border p-3">
          <FieldLegend variant="label">舵机方向</FieldLegend>
          <div className="flex flex-wrap items-center gap-3">
            <ToggleGroup type="single" variant="outline" size="sm" spacing={0} aria-label="舵机方向"
              value={String(installation)} disabled={busy || !state.active}
              onValueChange={value => {
                if (value !== '1' && value !== '-1') return
                setSampling(null); update({ direction: encoderDirection(value === '1' ? 1 : -1, driver, joint.id), limits: undefined })
              }}>
              <ToggleGroupItem value="1">正向</ToggleGroupItem>
              <ToggleGroupItem value="-1">反向</ToggleGroupItem>
            </ToggleGroup>
            <div className="ml-auto flex max-w-full items-center justify-end gap-3">
              {sampling && <p role="status" className="text-[13px] font-medium leading-5 text-primary">按图示旋转一定角度后点击确认</p>}
            <Button size="sm" variant="outline" data-direction-calibration disabled={disabled}
              onClick={() => {
                if (reading?.ticks == null) return
                if (!sampling) {
                  setStage('direction')
                  setSampling(beginDirectionCalibration(joint.id, reading.ticks, index))
                  return
                }
                try {
                  const direction = confirmDirectionCalibration(sampling, joint.id, reading.ticks)
                  update({ direction, limits: undefined })
                  setSampling(null)
                  setStage('limits')
                } catch (error) { void act(async () => { throw error }) }
              }}>{sampling ? '确认' : '校准'}</Button>
            </div>
          </div>
          {!sampling && <p className="text-xs leading-relaxed text-muted-foreground">正向表示与 RL 标准装配一致，反向表示相反。已知方向可直接选择；不确定时按模型箭头校准。</p>}
          {sampling && <small className="text-xs text-muted-foreground">起点 {sampling.startTicks} 刻度 · 至少轻转 8 刻度（约 0.70°），无需回到零位</small>}
        </FieldSet>
        <FieldSet className="rounded-xl border p-4">
          <FieldLegend variant="label">安全限位</FieldLegend>
          <p className="text-sm text-muted-foreground">已预填仿真角度。摆到安全端点后记录，程序会相对标准姿态自动识别负向或正向限位。</p>
          <FieldGroup className="grid grid-cols-2 items-start gap-3">
            {limits.map((angle, i) => <Field key={i} className="min-w-0">
              <FieldLabel htmlFor={`limit-${i}`}>{i === 0 ? '负向限位' : '正向限位'}（°）</FieldLabel>
              <div className="flex min-w-0 items-center gap-2">
              <Input className="min-w-0" id={`limit-${i}`} type="number" step="0.1" density="compact" value={Number.isFinite(angle) ? Number(angle.toFixed(2)) : ''}
                disabled={disabled} onChange={event => {
                  const next: [number, number] = [...limits]
                  next[i] = event.target.value === '' ? NaN : Number(event.target.value)
                  update({ limits: next })
                }} />
              <Button size="sm" variant="outline" className="shrink-0" disabled={busy || !moveTargets[i]}
                aria-label={`移动到${i === 0 ? '负向' : '正向'}限位位置`}
                onClick={() => {
                  setSampling(null)
                  void act(() => run('move_to_limit', limitMoveRequest({ state, fresh, id: joint.id,
                    ticks: ticksForAngle(angle, reference, referenceDegrees, sign), endpoints, reference, validEndpoints })), '移动请求已接受，请观察关节回读')
                }}>移动到此</Button>
              </div>
              <small className="text-xs text-muted-foreground">{Number.isFinite(angle) ? `${ticksForAngle(angle, reference, referenceDegrees, sign)} 刻度` : '请输入角度'}</small>
            </Field>)}
          </FieldGroup>
          {jointState?.mode === 'off' && <small className="text-xs text-muted-foreground">启用固定保持或柔顺跟随后，可移动到输入的限位位置进行检查。</small>}
          <div className="flex flex-wrap gap-2">
            <Button size="sm" variant="outline" disabled={disabled} onClick={() => {
              if (offset == null) return
              try { update({ limits: captureLimit(limits, offset, referenceDegrees) }); setStage('limits') }
              catch (error) { void act(async () => { throw error }) }
            }}>记录当前限位</Button>
            <Button size="sm" variant="ghost" disabled={disabled} onClick={() => { update({ limits: presetAngles(index) }); setStage('limits') }}>重置限位</Button>
          </div>
          {!validEndpoints && <Problem>负向限位必须小于正向限位，范围应包含采集的标定姿态。</Problem>}
        </FieldSet>
          <Button disabled={disabled || sign == null || !validEndpoints} onClick={async () => {
            if (sign == null || !endpoints) return
            if (await act(() => run('joint_calibration', { id: joint.id, direction: sign, min_ticks: endpoints[0], max_ticks: endpoints[1], mirror: index < 5 }),
              index < 5 ? '关节已暂存，并生成对称右腿配置' : '关节方向与限位已暂存')) {
              setStage('direction')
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
