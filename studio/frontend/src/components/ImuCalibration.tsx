import { useState } from 'react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { FieldGroup } from '@/components/ui/field'
import { Panel, Problem, useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'
import { captureImuPose, levelSavedImu, type ImuPose } from '@/lib/commissioning'
import { reusableImu } from '@/lib/calibration'

interface ImuCalibrationProps { session: DebugSession; saved?: () => void }
const poses: { pose: ImuPose; label: string; instruction: string }[] = [
  { pose: 'upright', label: '直立', instruction: '扶稳整只鸭子，使身体直立、双脚朝下。' },
  { pose: 'forward', label: '向前倾', instruction: '整只鸭子朝嘴巴方向前倾约 30°～60°，不要只转动头部。' },
  { pose: 'left', label: '向左倾', instruction: '朝鸭子自身左侧倾斜约 30°～60°；正面看时是画面右侧。' },
]

function DuckPose({ pose }: { pose: ImuPose }) {
  const front = pose === 'left'
  const rotation = pose === 'forward' ? 32 : pose === 'left' ? 32 : 0
  return <svg viewBox="0 0 240 220" role="img" aria-label={poses.find(p => p.pose === pose)?.label + '整鸭姿态示例'} className="mx-auto h-48 w-full max-w-64 text-primary">
    <path d="M20 197H220" stroke="currentColor" strokeWidth="2" opacity=".25" />
    <path d="M120 20V183" stroke="currentColor" strokeDasharray="4 6" opacity=".2" />
    <g transform={`rotate(${rotation} 120 168)`} fill="var(--color-background)" stroke="currentColor" strokeWidth="3" strokeLinejoin="round">
      <path d="M93 157L89 182H69V188H108L111 161M133 160L139 182H120V188H159L153 157" />
      <ellipse cx="120" cy="125" rx="43" ry="40" fill="var(--color-muted)" />
      <path d="M103 92V77Q106 65 123 66L137 79V100" />
      {front ? <>
        <rect x="91" y="40" width="58" height="43" rx="14" />
        <path d="M106 67H134L129 80H111Z" fill="var(--color-primary)" />
        <circle cx="103" cy="56" r="3" fill="currentColor" /><circle cx="137" cy="56" r="3" fill="currentColor" />
        <path d="M88 117L77 142M152 117L163 142" />
      </> : <>
        <rect x="103" y="38" width="55" height="44" rx="14" />
        <path d="M156 61L182 66L157 76Z" fill="var(--color-primary)" />
        <circle cx="144" cy="52" r="3" fill="currentColor" />
        <path d="M106 114Q137 112 133 141Q112 151 101 135" />
      </>}
    </g>
    {pose !== 'upright' && <g fill="none" stroke="currentColor" strokeWidth="3" strokeLinecap="round"><path d="M156 22Q199 34 204 72M193 64L204 75L214 62" /></g>}
    <text x="120" y="214" textAnchor="middle" fill="currentColor" className="text-xs">{front ? '正面 · 向鸭子左侧倾' : '侧面 · 嘴巴朝右'}</text>
  </svg>
}

export function ImuCalibration({ session, saved }: ImuCalibrationProps) {
  const { state, busy, run } = session
  const { act } = useFeedback()
  const [error, setError] = useState('')
  const [newMount, setNewMount] = useState(false)
  const progress = state?.imu_calibration
  const existing = !!state && reusableImu(state)
  const disabled = !state?.active || busy
  const showPoses = !existing || newMount || (progress?.upright && !progress.complete)
  async function capture(pose: ImuPose) {
    setError('')
    await act(async () => {
      try {
        const result = await captureImuPose(run, pose)
        if (result.imu_calibration.complete) { setNewMount(false); saved?.() }
      } catch (cause) {
        setError(cause instanceof Error ? cause.message : String(cause))
        throw cause
      }
    })
  }
  return <Panel title="身体 IMU · 姿态标定" description={showPoses ? "扶稳整只鸭子，按直立、前倾、左倾依次摆放，每个姿态保持静止至少 2 秒后点击校准。最后一步自动计算并保存安装方向。" : "按图示让身体直立，保持静止至少 2 秒，再点击调平并保存。"}>
    <FieldGroup>
      <p className="text-sm text-muted-foreground">{state?.imu ? '身体 IMU 在线 · gyro ' + state.imu.gyro.map(v => v.toFixed(3)).join(' / ') + ' rad/s' : '等待身体 IMU 数据'}</p>
      {existing && !showPoses && <DuckPose pose="upright" />}
      {existing && <div className="flex flex-wrap items-center gap-3">
        <Badge variant="secondary">安装方向已保存</Badge>
        <Button variant="outline" disabled={disabled} onClick={async () => {
          if (await act(() => levelSavedImu(run), '身体 IMU 水平校正已保存')) saved?.()
        }}>直立调平并保存</Button>
        {!newMount && <Button variant="ghost" disabled={disabled} onClick={() => setNewMount(true)}>重新标定安装方向</Button>}
      </div>}
      {showPoses && <div className="grid gap-4 lg:grid-cols-3">
        {poses.map(({ pose, label, instruction }, index) => {
          const complete = !!progress?.[pose]
          const previousReady = index === 0 || !!progress?.[poses[index - 1].pose]
          return <section key={pose} className="flex flex-col gap-3 rounded-xl border bg-gradient-to-b from-muted/40 to-background p-4">
            <div className="flex items-center justify-between gap-2"><h3 className="text-sm font-medium">{index + 1} · {label}</h3>{complete && <Badge variant="secondary">已采集</Badge>}</div>
            <DuckPose pose={pose} />
            <p className="min-h-16 text-sm text-muted-foreground">{instruction}保持静止后点击。</p>
            <Button variant={complete ? 'outline' : 'default'} disabled={disabled || !previousReady} onClick={() => void capture(pose)}>{complete ? '重新校准' : '校准'}</Button>
          </section>
        })}
      </div>}
      {showPoses && <small className="text-muted-foreground">示例展示整个身体姿态，与电路板朝向无关。重新采集前面的姿态会清除后续采集结果。</small>}
      <Problem>{error || state?.imu_error}</Problem>
    </FieldGroup>
  </Panel>
}
