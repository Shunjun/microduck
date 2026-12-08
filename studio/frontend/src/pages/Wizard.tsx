import { useEffect, useRef, useState } from 'react'
import { ArrowLeft, ArrowRight } from 'lucide-react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import {
  DebugNotices,
  DebugToolbar,
  ImuCalibration,
} from '@/components/DebugControls'
import { HardwareForm } from '@/components/HardwareForm'
import type { SettingsSectionHandle } from '@/components/HardwareSettings'
import { Heading, Problem, useFeedback } from '@/components/StudioUI'
import {
  canStartServoCheck,
  finishProblems,
  reusableImu,
} from '@/lib/calibration'
import { useDebug } from '@/lib/session'
import { robot } from '@/lib/api'
import type { Hardware } from '@/lib/model'
import { ReferenceCapture } from '@/components/CommissioningSteps'
import { JointGuide, type JointGuideHandle } from '@/components/JointGuide'
import { servoResponseCount, saveAndVerifyPort, startZeroCalibration, verifySerialStep, resumeCalibrationStep } from '@/lib/commissioning'

const steps = ['串口验证', '标准零点', '方向与限位', '身体 IMU']
const serialKey = (info: Hardware | null) => info ? JSON.stringify([info.configured_driver, info.configured_port, info.active_driver, info.effective_port]) : ''

interface WizardProps {
  info: Hardware | null
  refresh: () => Promise<void>
  done: () => void
}
export function Wizard({ info, refresh, done }: WizardProps) {
  const session = useDebug()
  const { state, run } = session
  const { act, confirm, notify } = useFeedback()
  const [step, setStep] = useState(0)
  const [hardwarePending, setHardwarePending] = useState(false)
  const [verifiedAt, setVerifiedAt] = useState(0)
  const [verifiedFor, setVerifiedFor] = useState('')
  const [verifying, setVerifying] = useState(false)
  const hardware = useRef<SettingsSectionHandle>(null)
  const [imuSaved, setImuSaved] = useState(false)
  const [finishing, setFinishing] = useState(false)
  const [guideReady, setGuideReady] = useState(false)
  const [stagingGuide, setStagingGuide] = useState(false)
  const guide = useRef<JointGuideHandle>(null)
  const autoProbed = useRef('')
  const initialStepLoaded = useRef(false)
  const [finishError, setFinishError] = useState('')
  useEffect(() => { setStep(0); initialStepLoaded.current = false }, [info?.effective_port, info?.active_driver])
  const xl330 = info?.active_driver === 'xl330'
  const count = servoResponseCount(state)
  const verified = !hardwarePending && verifiedFor === serialKey(info) && verifiedAt > 0 && count > 0
  const serialReady = canStartServoCheck(info) && !hardwarePending && !verifying
  const problems = state ? finishProblems(state) : ['等待读取标定状态。']
  const allowed = [serialReady && verified, xl330 || !!state?.reference_ticks,
    guideReady, imuSaved && !!state && reusableImu(state)]
  useEffect(() => {
    if (!state || !info || !verified || info.bus_status === 'reconfiguring' || initialStepLoaded.current) return
    initialStepLoaded.current = true
    const resumed = resumeCalibrationStep(state, verified, xl330)
    if (resumed) { setStep(resumed); setImuSaved(reusableImu(state)) }
  }, [state, info, verified, xl330])
  useEffect(() => {
    if (hardwarePending) { autoProbed.current = ''; return }
    if (!info || !canStartServoCheck(info) || verifying) return
    const key = serialKey(info)
    if (autoProbed.current === key) return
    autoProbed.current = key
    void run('probe').then(result => {
      if (servoResponseCount(result) > 0) { setVerifiedFor(key); setVerifiedAt(Date.now()) }
    }).catch(() => { /* Explicit retry remains available without saving unchanged configuration. */ })
  }, [info, hardwarePending, verifying, run])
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
      // Manual navigation owns this transition, even if the probe updates saved progress.
      initialStepLoaded.current = true
      await act(async () => {
        const { state: checked, step: following } = await verifySerialStep(run)
        setStep(following)
        setImuSaved(reusableImu(checked))
      })
    } else if (step === 2) {
      setStagingGuide(true)
      try {
        if (await act(async () => {
          if (!guide.current) throw Error('等待读取舵机设置')
          await guide.current.save()
        })) setStep(3)
      } finally { setStagingGuide(false) }
    } else setStep(i => i + 1)
  }
  async function startZero() {
    await act(() => startZeroCalibration(run, state))
  }
  async function finish() {
    if (!(await confirm('完成设备标定？', 'robotd 将卸力，把暂存的零位偏移和角度限位统一写入舵机 EEPROM 并逐颗读回验证。验证完成后保存初始化状态，再重新打开总线；运动需要另行启用。'))) return
    setFinishing(true); setFinishError('')
    try { await run('finish'); await refresh(); done(); notify('标定已完成，运动需要另行启用') }
    catch (cause) { setFinishError(cause instanceof Error ? cause.message : String(cause)) }
    finally { setFinishing(false) }
  }
  return <div className="flex min-w-0 flex-col gap-5">
    <Heading section="首次装机 / 标定向导" title="先让小鸭认识自己的身体。">{xl330 ? '先验证串口，沿用预设零位，再确认安装方向和安全行程。' : '先验证串口并保存标准零点，再检查方向与预设限位。'}</Heading>
    <ol aria-label="标定步骤" className="flex flex-wrap gap-2">{steps.map((name, i) => <li key={name} aria-current={i === step ? 'step' : undefined}>
      <Badge variant={i === step ? 'default' : 'outline'}>{i + 1} · {name}</Badge>
    </li>)}</ol>
    {step > 1 && <DebugToolbar session={session} commissioning driver={info?.active_driver} />}
    <DebugNotices session={session} />
    {step > 1 && state && !state.active && <p role="status" className="text-sm text-muted-foreground">请先开启调试模式，下方标定功能当前不可用。</p>}
    <fieldset disabled={step > 1 && (!state?.active)} inert={step > 1 && !state?.active || undefined} className="flex min-w-0 flex-col gap-5">
    {step === 0 && <>
      {info ? <fieldset disabled={verifying} className="min-w-0">
        <HardwareForm key={info.configured_driver + info.configured_port} info={info} refresh={refresh}
          wizard servoVerified={verified} onPending={setHardwarePending} ref={hardware} onSave={() => void saveAndVerify()}>
          <div className="flex flex-wrap items-center gap-3">
            <Button type="submit" disabled={verifying}>{verifying ? '验证中…' : hardwarePending ? '保存并验证' : '重新验证'}</Button>
            {verified && <p role="status" className="text-sm text-muted-foreground">检测到 {count} 颗舵机</p>}
          </div>
        </HardwareForm>
      </fieldset> : <p>等待读取串口配置…</p>}
    </>}
    {step === 1 && <ReferenceCapture session={session} driver={info?.active_driver} start={() => void startZero()} />}
    {step === 2 && <>
      <JointGuide ref={guide} session={session} driver={info?.active_driver} onReadyChange={setGuideReady} />
    </>}
    {step === 3 && <>
      <ImuCalibration session={session} saved={() => setImuSaved(true)} />
      {!imuSaved && state && reusableImu(state) && <Button variant="outline" className="self-start" onClick={() => setImuSaved(true)}>沿用已保存的身体 IMU 标定</Button>}
    </>}
    {step === 3 && <>
      {problems.length > 0 && <ul className="list-disc pl-5 text-sm">{problems.map(p => <li key={p}>{p}</li>)}</ul>}
      <Problem>{finishError}</Problem>
    </>}
    <div className="flex items-center justify-between gap-3">
      <Button variant="outline" disabled={step === 0 || finishing} onClick={() => setStep(i => i - 1)}><ArrowLeft data-icon="inline-start" />上一步</Button>

      {step < 3 ? <Button disabled={stagingGuide || !allowed[step] || (step > 0 && !state?.active)} onClick={next}>下一步<ArrowRight data-icon="inline-end" /></Button>
        : <Button disabled={finishing || !serialReady || !state?.active || !allowed[3] || problems.length > 0} onClick={finish}>完成标定</Button>}
    </div>
    </fieldset>
  </div>
}
