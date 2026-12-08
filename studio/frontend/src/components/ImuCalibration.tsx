import { useMemo, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { FieldGroup } from '@/components/ui/field'
import { Panel, Problem, useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'
import { captureImuPose, levelSavedImu, type ImuPose } from '@/lib/commissioning'
import { reusableImu } from '@/lib/calibration'
import { PoseView } from './PoseView'
import { imuPoseView } from '@/lib/imu-pose'

interface ImuCalibrationProps { session: DebugSession; saved?: () => void }
const poses: { pose: ImuPose; label: string; instruction: string }[] = [
  { pose: 'upright', label: '直立', instruction: '扶稳整只鸭子，使躯干竖直、背部基准面垂直于地面，双脚朝下。' },
  { pose: 'forward', label: '向前倾', instruction: '整只鸭子朝嘴巴方向前倾约 30°～60°，不要只转动头部。' },
  { pose: 'left', label: '向左倾', instruction: '朝鸭子自身左侧倾斜约 30°～60°；正面看时是画面右侧。' },
]

function DuckPose({ pose }: { pose: ImuPose }) {
  const illustration = useMemo(() => imuPoseView(pose), [pose])
  const label = poses.find(item => item.pose === pose)?.label ?? ''
  return <div className="flex h-60 min-w-0" role="img" aria-label={`${label}整鸭姿态示例`}>
    <PoseView angles={illustration.angles} orientation={illustration.orientation}
      view={illustration.camera} interactive={false} label={`${label} · 整体模型示意`} />
  </div>
}

export function ImuCalibration({ session, saved }: ImuCalibrationProps) {
  const { state, run } = session
  const { act } = useFeedback()
  const [error, setError] = useState('')
  const [newMount, setNewMount] = useState(false)
  const progress = state?.imu_calibration
  const existing = !!state && reusableImu(state)
  const disabled = !state?.active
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
  return <Panel title="身体 IMU · 姿态标定" description={showPoses ? "按直立、前倾、左倾依次摆放，点击校准采集当前姿态。最后一步自动计算并保存安装方向。" : "按图示让身体直立，点击调平并保存当前姿态。"}>
    <FieldGroup>
      <p className="text-sm text-muted-foreground">{state?.imu ? '身体 IMU 在线 · gyro ' + state.imu.gyro.map(v => v.toFixed(3)).join(' / ') + ' rad/s' : '等待身体 IMU 数据'}</p>
      {existing && !showPoses && <DuckPose pose="upright" />}
      {existing && <div className="flex flex-wrap items-center gap-3">
        <Badge variant="secondary">安装方向已保存</Badge>
        <div className="ml-auto flex flex-wrap items-center justify-end gap-3">
          {!newMount && <Button variant="ghost" disabled={disabled} onClick={() => setNewMount(true)}>重新标定安装方向</Button>}
          <Button disabled={disabled} onClick={async () => {
            if (await act(() => levelSavedImu(run), '身体 IMU 水平校正已保存')) saved?.()
          }}>直立调平并保存</Button>
        </div>
      </div>}
      {showPoses && <div className="grid gap-4 lg:grid-cols-3">
        {poses.map(({ pose, label, instruction }, index) => {
          const complete = !!progress?.[pose]
          const previousReady = index === 0 || !!progress?.[poses[index - 1].pose]
          return <section key={pose} className="flex flex-col gap-3 rounded-xl border bg-gradient-to-b from-muted/40 to-background p-4">
            <div className="flex items-center justify-between gap-2"><h3 className="text-sm font-medium">{index + 1} · {label}</h3>{complete && <Badge variant="secondary">已采集</Badge>}</div>
            <DuckPose pose={pose} />
            <p className="min-h-16 text-sm text-muted-foreground">{instruction}摆到图示姿态后点击校准。</p>
            <Button variant={complete ? 'outline' : 'default'} disabled={disabled || !previousReady} onClick={() => void capture(pose)}>{complete ? '重新校准' : '校准'}</Button>
          </section>
        })}
      </div>}
      {showPoses && <small className="text-muted-foreground">示例展示整个身体姿态，与电路板朝向无关。重新采集前面的姿态会清除后续采集结果。</small>}
      <Problem>{error || state?.imu_error}</Problem>
    </FieldGroup>
  </Panel>
}
