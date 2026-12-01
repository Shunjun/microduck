import { useEffect, useRef, useState } from 'react'
import { ArrowLeft, ArrowRight } from 'lucide-react'
import { Button } from '@/components/ui/button'
import { FieldGroup } from '@/components/ui/field'
import { Badge } from '@/components/ui/badge'
import {
  DebugNotices,
  DebugToolbar,
  ImuCalibration,
  JointTable,
} from '@/components/DebugControls'
import { HardwareForm } from '@/components/HardwareForm'
import type { SettingsSectionHandle } from '@/components/HardwareSettings'
import { Heading, Panel, Problem, TextField, useFeedback } from '@/components/StudioUI'
import {
  canStartServoCheck,
  finishProblems,
  reusablePose,
  reusableImu,
} from '@/lib/calibration'
import { useDebug, type DebugSession } from '@/lib/session'
import { robot } from '@/lib/api'
import type { Hardware } from '@/lib/model'
import { JointGuide, ReferenceCapture } from '@/components/CommissioningSteps'
import { guidedJointsReady, servoResponseCount, saveAndVerifyPort, startReferenceStep, resumeCalibrationStep } from '@/lib/commissioning'

const steps = ['串口验证', '标准零点', '方向与限位', '身体 IMU', '检查并完成']
const serialKey = (info: Hardware | null) => info ? JSON.stringify([info.configured_driver, info.configured_port, info.active_driver, info.effective_port]) : ''

function UnitSettings({ session }: { session: DebugSession }) {
  const { state, busy, run } = session
  const [speed, setSpeed] = useState<string | null>(null)
  const [current, setCurrent] = useState<string | null>(null)
  const { act } = useFeedback()
  const speedValue = speed ?? String(state?.speed_rad_s_per_unit ?? '')
  const currentValue = current ?? String(state?.current_ma_per_unit ?? '')
  return (
    <Panel
      title="确认设备换算单位"
      description="使用该舵机型号已核实的单位。两项均需为正数，缺少任一项将无法完成标定。"
    >
      <form
        onSubmit={(e) => {
          e.preventDefault()
          void act(async () => {
            const s = Number(speedValue),
              c = Number(currentValue)
            if (!Number.isFinite(s) || !Number.isFinite(c) || s <= 0 || c <= 0)
              throw Error('请输入两个已确认的正数')
            await run('units', { speed_rad_s_per_unit: s, current_ma_per_unit: c })
            setSpeed(null)
            setCurrent(null)
          }, '速度和电流单位已暂存')
        }}
      >
        <FieldGroup>
          <div className="grid gap-4 sm:grid-cols-2">
            <TextField
              label="速度（rad/s 每原始单位）"
              type="number"
              step="any"
              value={speedValue}
              onChange={(e) => setSpeed(e.target.value)}
              required
            />
            <TextField
              label="电流（mA 每原始单位）"
              type="number"
              step="any"
              value={currentValue}
              onChange={(e) => setCurrent(e.target.value)}
              required
            />
          </div>
          <Button className="self-start" disabled={!state?.active || busy}>
            暂存换算单位
          </Button>
        </FieldGroup>
      </form>
    </Panel>
  )
}
interface WizardProps {
  info: Hardware | null
  refresh: () => Promise<void>
  done: () => void
}
export function Wizard({ info, refresh, done }: WizardProps) {
  const session = useDebug()
  const { state, run, busy } = session
  const { act, confirm, notify } = useFeedback()
  const [step, setStep] = useState(0)
  const [hardwarePending, setHardwarePending] = useState(false)
  const [verifiedAt, setVerifiedAt] = useState(0)
  const [verifiedFor, setVerifiedFor] = useState('')
  const [verifying, setVerifying] = useState(false)
  const hardware = useRef<SettingsSectionHandle>(null)
  const [imuSaved, setImuSaved] = useState(false)
  const [finishing, setFinishing] = useState(false)
  const autoProbed = useRef('')
  const initialStepLoaded = useRef(false)
  const [finishError, setFinishError] = useState('')
  useEffect(() => { setStep(0) }, [info?.effective_port, info?.active_driver])
  const xl330 = info?.active_driver === 'xl330'
  const count = servoResponseCount(state)
  const verified = !hardwarePending && verifiedFor === serialKey(info) && verifiedAt > 0 && count > 0
  const serialReady = canStartServoCheck(info) && !hardwarePending && !verifying
  const problems = state ? finishProblems(state) : ['等待读取标定状态。']
  const allowed = [serialReady && verified, xl330 || !!state?.reference_ticks,
    guidedJointsReady(state) && !!state && reusablePose(state), imuSaved && !!state && reusableImu(state)]
  useEffect(() => {
    if (!state || !info || info.bus_status === 'reconfiguring' || initialStepLoaded.current) return
    initialStepLoaded.current = true
    const resumed = resumeCalibrationStep(state)
    if (resumed) { setStep(resumed); setImuSaved(reusableImu(state)) }
  }, [state, info])
  useEffect(() => {
    if (hardwarePending) { autoProbed.current = ''; return }
    if (!info || !canStartServoCheck(info) || busy || verifying) return
    const key = serialKey(info)
    if (autoProbed.current === key) return
    autoProbed.current = key
    void run('probe').then(result => {
      if (servoResponseCount(result) > 0) { setVerifiedFor(key); setVerifiedAt(Date.now()) }
    }).catch(() => { /* Explicit retry remains available without saving unchanged configuration. */ })
  }, [info, hardwarePending, busy, verifying, run])
  async function saveAndVerify() {
    setVerifying(true)
    setVerifiedAt(0)
    try {
      await act(async () => {
        if (!hardware.current) throw Error('硬件配置尚未读取完成')
        const result = await saveAndVerifyPort({
          save: hardwarePending ? hardware.current.prepareSave() : async () => {},
          hardware: () => robot.request<Hardware>('robot.hardware'),
          probe: () => run('probe'),
        })
        setVerifiedFor(serialKey(result.info))
        setVerifiedAt(Date.now())
      }, '配置已保存，串口验证通过')
    } finally {
      await refresh()
      setVerifying(false)
    }
  }
  async function next() {
    if (step === 0) {
      const resumed = resumeCalibrationStep(state)
      if (!resumed && !(await confirm(xl330 ? '进入方向与限位设置？' : '进入摆姿标定？', xl330 ? 'XL330 沿用预设零位。请扶稳鸭子，进入调试后确认安装方向和安全行程。' : '请先扶稳鸭子。新建标定会重置全部临时中位和本轮关节进度，完成前不写配置。'))) return
      await act(async () => {
        const checked = await run('probe')
        if (!servoResponseCount(checked)) throw Error('当前串口没有读到有效舵机，请检查连接')
        const current = resumeCalibrationStep(checked)
        if (current) { setStep(current); setImuSaved(reusableImu(checked)); return }
        if (xl330) {
          if (!checked.active) await run('enter')
          setStep(1)
          return
        }
        await startReferenceStep({
          enter: checked.active ? undefined : () => run('enter'),
          prepare: () => run('reference_prepare'),
          follow: () => run('mode', { mode: 'follow', p: checked.p }),
          advance: () => setStep(1),
        })
      })
    } else setStep(i => i + 1)
  }
  async function finish() {
    if (!(await confirm('完成设备标定？', 'robotd 将卸力，把零位偏移与限位写入舵机并逐颗回读验证。验证完成后保存初始化状态，再重新打开总线；运动需要另行启用。'))) return
    setFinishing(true); setFinishError('')
    try { await run('finish'); await refresh(); done(); notify('标定已完成，运动需要另行启用') }
    catch (cause) { setFinishError(cause instanceof Error ? cause.message : String(cause)) }
    finally { setFinishing(false) }
  }
  return <div className="flex min-w-0 flex-col gap-5">
    <Heading section="首次装机 / 标定向导" title="先让小鸭认识自己的身体。">{xl330 ? '先验证串口，沿用预设零位，再确认安装方向和安全行程。' : '先验证串口并保存标准零点，再逐关节确认方向和安全行程。'}</Heading>
    <ol aria-label="标定步骤" className="flex flex-wrap gap-2">{steps.map((name, i) => <li key={name} aria-current={i === step ? 'step' : undefined}>
      <Badge variant={i === step ? 'default' : 'outline'}>{i + 1} · {name}</Badge>
    </li>)}</ol>
    {step > 0 && <DebugToolbar session={session} commissioning driver={info?.active_driver} started={() => { setStep(1); setImuSaved(false) }} />}
    <DebugNotices session={session} />
    {step > 0 && state && !state.active && <p role="status" className="text-sm text-muted-foreground">请先开启调试模式，下方标定功能当前不可用。</p>}
    <fieldset disabled={step > 0 && (!state?.active || busy)} inert={step > 0 && !state?.active || undefined} className="flex min-w-0 flex-col gap-5 disabled:opacity-60">
    {step === 0 && <>
      {info ? <fieldset disabled={verifying || busy} className="min-w-0">
        <HardwareForm key={info.configured_driver + info.configured_port} info={info} refresh={refresh}
          wizard servoVerified={verified} onPending={setHardwarePending} ref={hardware} onSave={() => void saveAndVerify()}>
          <div className="flex flex-wrap items-center gap-3">
            <Button type="submit" disabled={verifying || busy}>{verifying ? '验证中…' : hardwarePending ? '保存并验证' : '重新验证'}</Button>
            {verified && <p role="status" className="text-sm text-muted-foreground">检测到 {count} 颗舵机</p>}
          </div>
        </HardwareForm>
      </fieldset> : <p>等待读取串口配置…</p>}
    </>}
    {step === 1 && <ReferenceCapture session={session} driver={info?.active_driver} />}
    {step === 2 && <>
      <JointGuide session={session} driver={info?.active_driver} />
      <p className="text-sm text-muted-foreground">已暂存 {state?.joint_calibrated.filter(Boolean).length ?? 0} / 15 个关节（包括镜像项）。</p>
      <JointTable session={session} edit={false} />
    </>}
    {step === 3 && <>
      <ImuCalibration session={session} saved={() => setImuSaved(true)} />
      {!imuSaved && state && reusableImu(state) && <Button variant="outline" className="self-start" onClick={() => setImuSaved(true)}>沿用已保存的身体 IMU 标定</Button>}
    </>}
    {step === 4 && <>
      <UnitSettings session={session} />
      <Panel title="完成前检查" description="校验本轮暂存标定，完成后统一写入配置并保持卸力。">
        {problems.length ? <ul className="list-disc pl-5 text-sm">{problems.map(p => <li key={p}>{p}</li>)}</ul> : <p className="text-sm">标定数据已暂存，完成后才写入配置。</p>}
        <Problem>{finishError || (state ? state.calibration_error : info?.calibration_error)}</Problem>
      </Panel>
    </>}
    <div className="flex items-center justify-between gap-3">
      <Button variant="outline" disabled={step === 0 || busy || finishing} onClick={() => setStep(i => i - 1)}><ArrowLeft data-icon="inline-start" />上一步</Button>
      {state?.active && <Button variant="ghost" disabled={busy || finishing} onClick={async () => {
        if (!(await confirm('取消本轮标定？', '请先扶稳鸭子。关节会卸力并恢复进入前的偏移，本轮暂存修改将丢弃，原配置文件不变。'))) return
        await act(async () => { await run('exit'); setStep(0); setImuSaved(false); setVerifiedAt(0) }, '本轮标定已取消，原配置未改动')
      }}>取消本轮标定</Button>}
      {step < 4 ? <Button disabled={!allowed[step] || busy || (step > 0 && !state?.active)} onClick={next}>下一步<ArrowRight data-icon="inline-end" /></Button>
        : <Button disabled={busy || finishing || !serialReady || !state?.active || problems.length > 0} onClick={finish}>完成标定</Button>}
    </div>
    </fieldset>
  </div>
}
