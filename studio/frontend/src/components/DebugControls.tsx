import { useId, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { Switch } from '@/components/ui/switch'
import { Field, FieldGroup, FieldLabel } from '@/components/ui/field'
import { Slider } from '@/components/ui/slider'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import {
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableHeader,
  TableRow,
} from '@/components/ui/table'
import { Input } from '@/components/ui/input'
import { Choice, Panel, Problem, TextField, useFeedback } from './StudioUI'
import type { DebugSession } from '@/lib/session'
import type { Joint, DebugState } from '@/lib/model'
import { labels, jointDisplayOrder } from '@/lib/motion'
import { PoseView } from './PoseView'
import { JointModeControl } from './JointModeControl'
import { JointAngleMove } from './JointAngleMove'
import { canEditZero, jointLimits, POSITION_MIN_TICKS, POSITION_MAX_TICKS } from '@/lib/calibration'
import { installationDirection, encoderDirection, referenceOffsetDegrees, debugModeRequest, setDebugEnabled, jointMotionProblem, uniformJointMode, applyDebugGain } from '@/lib/commissioning'

interface SessionProps {
  session: DebugSession
}
const modes = { off: '卸力', hold: '固定保持', follow: '柔顺跟随' }
interface ToolbarProps extends SessionProps {
  driver?: string
  commissioning?: boolean
  started?: () => void
}
export function DebugToolbar({ session, commissioning = false, started, driver = 'feetech1910' }: ToolbarProps) {
  const { state, busy, run } = session
  const { act, confirm } = useFeedback()
  const id = useId()
  const [changing, setChanging] = useState(false)
  const capturedZero = state?.reference_ticks && state.reference.every(angle => Math.abs(angle) < 1e-9)
    ? state.reference_ticks : null
  const zeroReady = state?.settings.length === 15 && state.settings.every((j, index) =>
    Number.isInteger(j.zero_ticks) || (capturedZero && Number.isInteger(capturedZero[index])))
  const zeroProblem = !state?.active ? '请先开启调试模式'
    : !zeroReady ? '请先采集模型零位'
    : state.joint_states.some(j => j.mode === 'off') ? '请先启用所有关节的保持或跟随'
    : state.joint_states.some(j => j.mode === 'moving') ? '请等待当前运动完成'
    : !session.fresh ? '等待新鲜关节回读' : null
  const homeProblem = !state?.active ? '请先开启调试模式'
    : !state.settings.every(j => jointLimits(j) && j.zero_ticks != null) ? '请先完成所有关节的零位、方向与限位'
    : state.joint_states.some(j => j.mode === 'off') ? '请先启用所有关节的保持或跟随'
    : state.joint_states.some(j => j.mode === 'moving') ? '请等待当前运动完成'
    : !session.fresh ? '等待新鲜关节回读' : null
  return <div className="flex flex-wrap items-center gap-3">
    <Field orientation="horizontal" className="w-auto">
      <FieldLabel htmlFor={id}>调试模式</FieldLabel>
      <Switch id={id} checked={!!state?.active} disabled={busy || changing || !state}
        onCheckedChange={async enabled => {
          if (!(await confirm(enabled ? '开启调试模式？' : '关闭调试模式？', enabled
            ? '请先扶稳鸭子。进入调试会暂停正常运动并卸力，恢复已保存进度。'
            : state?.calibration_temporary ? '将卸力并退出调试，已保存的标定进度会保留。' : '关节将卸力并退出调试会话，运动需要另行启用。'))) return
          setChanging(true)
          try { await act(() => setDebugEnabled(enabled, commissioning, state?.p ?? 20, { run, started }), enabled ? '调试模式已开启' : '调试模式已关闭') }
          finally { setChanging(false) }
        }} />
    </Field>
    <Badge variant="secondary">{state?.simulated ? '模拟设备 · ' : ''}{state?.active ? commissioning ? '标定中' : '已开启' : '已关闭'}</Badge>
    <Button size="sm" variant="outline" title={zeroProblem ?? undefined}
      disabled={busy || !!zeroProblem}
      onClick={async () => {
        if (await confirm('回到模型 0 位？', '所有关节将前往已标定的模型零位，不要求先设置方向和机械限位。请扶稳鸭子，并确认关节活动空间。'))
          await act(() => run('return_zero'), '零位请求已发送')
      }}>回到 0 位</Button>
    <Button size="sm" variant="outline" title={homeProblem ?? undefined}
      disabled={busy || !!homeProblem}
      onClick={async () => {
        if (await confirm('回到标准站姿？', '各关节将前往 RL 标准站姿的预设角度。请扶稳鸭子，并确认关节活动空间。'))
          await act(() => run('home'), '标准站姿请求已发送')
      }}>回到标准站姿</Button>
    <Modes session={session} needsReference={commissioning && driver !== 'xl330' && !!state?.calibration_required && !state.reference_ticks} />
  </div>
}

interface ModesProps extends SessionProps { needsReference?: boolean }
function Modes({ session, needsReference = false }: ModesProps) {
  const { state, busy, run } = session
  const [draft, setDraft] = useState<string | null>(null)
  const value = draft ?? String(state?.p ?? 20)
  const valid = value.trim() !== '' && Number.isInteger(Number(value)) && Number(value) >= 0 && Number(value) <= 254
  const { act } = useFeedback()
  const batchMode = uniformJointMode(state?.joint_states)
  async function change(mode: DebugState['mode']) {
    if (await act(() => run('mode', debugModeRequest(mode, value, state?.p ?? 20)))) setDraft(null)
  }
  return <div className="flex flex-wrap items-center gap-3">
    <span className="text-sm text-muted-foreground">批量保持方式</span>
    <ToggleGroup aria-label="批量保持方式" type="single" variant="outline" size="sm"
      disabled={!state?.active || busy} value={batchMode}
      onValueChange={v => { if (v === 'off' || v === 'hold' || v === 'follow') void change(v) }}>
      {Object.entries(modes).map(([mode, label]) => <ToggleGroupItem key={mode} value={mode}
        disabled={mode !== 'off' && ((needsReference && !state?.reference_prepared) || (mode === 'hold' && !state?.settings.every(jointLimits)))}>{label}</ToggleGroupItem>)}
    </ToggleGroup>
    {state && !batchMode && <Badge variant="secondary">独立控制</Badge>}
    <form onSubmit={event => {
      event.preventDefault()
      if (state?.active && !busy && valid) void act(async () => { await applyDebugGain(run, value); setDraft(null) })
    }}>
      <Field orientation="horizontal" className="w-auto">
        <FieldLabel htmlFor="hold-gain">P</FieldLabel>
        <Input id="hold-gain" aria-label="调试 P" type="number" density="compact" className="w-20"
          min={0} max={254} step={1} required value={value} disabled={!state?.active || busy}
          onChange={event => setDraft(event.target.value)} />
        <Button type="submit" size="sm" variant="outline" disabled={!state?.active || busy || !valid}>应用</Button>
      </Field>
    </form>
  </div>
}

interface TableProps {
  driver: string | undefined
  session: DebugSession
  selected?: number
  onSelect?: (i: number) => void
  edit?: boolean
  applied?: (value: boolean, changed?: boolean) => void
}
export function JointTable({ session, driver, selected, onSelect, edit = true, applied }: TableProps) {
  const { state, run, busy } = session
  const { act } = useFeedback()
  const [draft, setDraft] = useState<Record<number, Partial<Joint>>>({})
  if (!state) return null
  const disabled = !state.active || busy || state.joint_states.length !== 15 || state.joint_states.some(joint => joint.mode !== 'off')
  const set = (id: number, change: Partial<Joint>) => {
    applied?.(false)
    setDraft((prev) => ({ ...prev, [id]: { ...prev[id], ...change } }))
  }
  async function apply() {
    if (!state) return
    const joints = state.settings.map((j) => ({ ...j, ...draft[j.id] }))
    if (
      await act(
        () => run('settings', { joints }),
        '方向与限位已应用到本次会话，保存标准姿态时写入文件',
      )
    ) {
      setDraft({})
      const changed = joints.some((joint, i) => {
        const previous = state.settings[i]
        return (
          joint.direction !== previous.direction ||
          joint.min_ticks !== previous.min_ticks ||
          joint.max_ticks !== previous.max_ticks
        )
      })
      applied?.(true, changed)
    }
  }
  return (
    <Panel
      title="关节读数"
      description={
        '在线 ' +
        state.readings.filter((r) => r.ticks !== null && !r.error).length +
        ' / 15 · ' +
        (session.fresh ? '实时回读' : state.active ? '反馈已过期' : '未采样')
      }
    >
      <Table>
        <TableHeader>
          <TableRow>
            {[
              '关节 / ID',
              '编码器',
              'P',
              '输出上限',
              '电压 / 温度',
              '零位',
              '方向', '限位范围', '目标角度（模型 0°）', '运行模式 / 扭矩',
            ].map((v) => (
              <TableHead key={v}>{v}</TableHead>
            ))}
          </TableRow>
        </TableHeader>
        <TableBody>
          {jointDisplayOrder.map(i => {
            const joint = state.settings[i]
            const j = { ...joint, ...draft[joint.id] }
            const r = state.readings.find((v) => v.id === j.id)
            const rowDisabled = !state.active || busy || state.joint_states.find(item => item.id === j.id)?.mode !== 'off'
            const angle =
              r?.ticks != null && joint.zero_ticks != null && joint.direction
                ? (((r.ticks - joint.zero_ticks) * joint.direction * 360) / 4096).toFixed(1) + '°'
                : '未标定'
            return (
              <TableRow key={j.id} data-state={selected === i ? 'selected' : undefined}>
                <TableCell title={state.names[i]}>
                  {onSelect ? (
                    <Button variant="ghost" size="sm" onClick={() => onSelect(i)}>
                      {labels[i]} / {j.id}
                    </Button>
                  ) : (
                    labels[i] + ' / ' + j.id
                  )}
                </TableCell>
                <TableCell title={r?.error || undefined}>
                  {r?.error ?? r?.ticks ?? '—'}
                  {state.reference_ticks && <small className="block text-xs text-muted-foreground">
                    {referenceOffsetDegrees(r?.ticks, state.reference_ticks[i], joint.direction) == null
                      ? '已记录零点 · 方向待确认'
                      : referenceOffsetDegrees(r?.ticks, state.reference_ticks[i], joint.direction)!.toFixed(2) + '° · 相对采集姿态'}
                  </small>}
                  {!state.reference_ticks && <small className="block text-xs text-muted-foreground">{angle}</small>}
                </TableCell>
                <TableCell>{r?.p ?? '—'}</TableCell>
                <TableCell>{r?.output_limit == null ? '—' : (r.output_limit / 10).toFixed(1) + '%'}</TableCell>
                <TableCell>
                  {r?.voltage == null ? '—' : r.voltage.toFixed(1) + ' V'} /{' '}
                  {r?.temperature == null ? '—' : r.temperature + '°'}
                </TableCell>
                <TableCell>{j.zero_ticks ?? '—'}</TableCell>
                {edit ? (
                  <>
                    <TableCell>
                      <Choice
                        compact
                        disabled={rowDisabled || !driver}
                        label={labels[i] + '方向'}
                        value={String(installationDirection(j.direction, driver, j.id) ?? 'unset')}
                        options={[
                          ['unset', '未设置'],
                          ['1', '正向'],
                          ['-1', '反向'],
                        ]}
                        onChange={(v) => set(j.id, { direction: v === 'unset' ? null : encoderDirection(v === '1' ? 1 : -1, driver, j.id) })}
                      />
                    </TableCell>
                    <TableCell>
                      <div className="flex flex-col gap-1.5">
                    {(['min_ticks', 'max_ticks'] as const).map((key, k) => (
                      <div key={key} className="flex items-center gap-2">
                        <span className="text-xs text-muted-foreground">{k ? '最大' : '最小'}</span>
                        <Input
                          type="number"
                          min={POSITION_MIN_TICKS}
                          max={POSITION_MAX_TICKS}
                          step={1}
                          className="w-22"
                          density="compact"
                          disabled={rowDisabled}
                          aria-label={labels[i] + (k ? '最大位置' : '最小位置')}
                          value={j[key] ?? ''}
                          onChange={(e) =>
                            set(j.id, {
                              [key]: e.target.value === '' ? null : Number(e.target.value),
                            })
                          }
                        />
                      </div>
                    ))}
                      </div>
                    </TableCell>
                  </>
                ) : <>
                  <TableCell>{!driver ? '—' : installationDirection(j.direction, driver, j.id) === 1 ? '正向' : j.direction != null ? '反向' : '未确认'}{state.mirrored?.[i] && <small className="block text-xs text-muted-foreground">镜像推导</small>}</TableCell>
                  <TableCell>
                    <span className="whitespace-nowrap font-mono tabular-nums">{j.min_ticks ?? '—'} ～ {j.max_ticks ?? '—'}</span>
                    {state.reference_ticks && <small className="block whitespace-nowrap text-xs text-muted-foreground">
                      {referenceOffsetDegrees(j.min_ticks, state.reference_ticks[i], j.direction)?.toFixed(2) ?? '—'}° ～ {referenceOffsetDegrees(j.max_ticks, state.reference_ticks[i], j.direction)?.toFixed(2) ?? '—'}°
                    </small>}
                  </TableCell>
                </>}
                <TableCell><JointAngleMove session={session} index={i} /></TableCell>
                <TableCell>
                  <div className="flex items-center gap-2">
                    <JointModeControl session={session} id={j.id} label={labels[i]} />
                    <small className="whitespace-nowrap text-xs text-muted-foreground">{r?.torque == null ? '扭矩未知' : r.torque ? '已使能' : '已卸力'}</small>
                  </div>
                </TableCell>
              </TableRow>
            )
          })}
        </TableBody>
      </Table>
      {edit && (
        <div className="mt-4 flex flex-wrap items-center gap-3">
          <Button disabled={disabled} onClick={apply}>
            应用方向与限位
          </Button>
          <small className="text-muted-foreground">
            单颗卸力后可编辑；全部关节卸力后应用，采集并保存标准姿态时写入设备。
          </small>
        </div>
      )}
    </Panel>
  )
}

interface JointEditorProps {
  session: DebugSession
  index: number
  onIndex: (i: number) => void
}
export function JointZeroControl({ session, index, onIndex }: JointEditorProps) {
  const { state, busy, run } = session
  const j = state!.settings[index]
  const [zero, setZero] = useState<string | null>(null)
  const { act, confirm } = useFeedback()
  const zeroDisabled = busy || !canEditZero(state!, j)
  async function saveZero() {
    const value = Number(zero ?? j.zero_ticks)
    if (
      await confirm(
        '校准 ' + labels[index] + ' 的零位？',
        '将输入位置设为 0°，对应舵机中位 2048。偏移保存在设备，启动时写入舵机；保存后保持卸力。',
      )
    )
      if (await act(() => run('set_zero', { id: j.id, ticks: value }), '该关节中位偏移已保存并写入舵机'))
        setZero(null)
  }
  return (
    <>
      <Choice
        label="选中关节"
        value={String(index)}
        onChange={(v) => onIndex(Number(v))}
        options={jointDisplayOrder.map(i => [String(i), labels[i] + ' / ID ' + state!.settings[i].id])}
      />
      <TextField
        label="作为 0° 的位置（当前编码器计数）"
        disabled={zeroDisabled}
        type="number"
        min={POSITION_MIN_TICKS}
        max={POSITION_MAX_TICKS}
        value={zero ?? j.zero_ticks ?? ''}
        onChange={(e) => setZero(e.target.value)}
        hint="先保存姿态标定并将全部关节卸力。输入当前坐标中希望作为 0° 的读数，保存后该位置归中为 2048。"
      />
      <Button
        variant="outline"
        disabled={
          zeroDisabled ||
          zero === null ||
          zero === '' ||
          !Number.isInteger(Number(zero)) ||
          Number(zero) < POSITION_MIN_TICKS ||
          Number(zero) > POSITION_MAX_TICKS
        }
        onClick={saveZero}
      >
        保存该关节零位
      </Button>
    </>
  )
}

export function JointEditor({ session, index, onIndex }: JointEditorProps) {
  const { state, busy, run, fresh } = session
  const j = state!.settings[index]
  const reading = state!.readings.find((v) => v.id === j.id)
  const [ticks, setTicks] = useState(String(reading?.ticks ?? j.zero_ticks ?? ''))
  const [p, setP] = useState(String(reading?.p ?? ''))
  const { act } = useFeedback()
  const disabled = busy || !state!.active
  const motionProblem = jointMotionProblem(state!, fresh, j.id)
  const positionDisabled = disabled || !!motionProblem
  const min = 0, max = 4095
  const validTicks =
    ticks !== '' && Number.isInteger(Number(ticks)) && Number(ticks) >= min && Number(ticks) <= max
  return (
    <Panel title="单关节控制" description="调整输入值后，点击对应按钮才会发送请求。">
      <FieldGroup>
        <JointZeroControl session={session} index={index} onIndex={onIndex} />
        <JointModeControl session={session} id={j.id} label={labels[index]} />
        <TextField
          label="目标编码器位置"
          type="number"
          min={min}
          max={max}
          disabled={positionDisabled}
          value={ticks}
          onChange={(e) => setTicks(e.target.value)}
        />
        {max > min && (
          <Slider
            aria-label="目标编码器位置"
            min={min}
            max={max}
            disabled={positionDisabled}
            value={[validTicks ? Number(ticks) : min]}
            onValueChange={(v) => setTicks(String(v[0]))}
          />
        )}
        <Button
          disabled={positionDisabled || !validTicks}
          onClick={() =>
            act(
              () => run('position', { id: j.id, ticks: Number(ticks) }),
              '位置目标已接受，请观察关节回读',
            )
          }
        >
          移动到目标
        </Button>
        {motionProblem && <small className="text-xs text-muted-foreground">{motionProblem}</small>}
        <TextField
          label="关节 P"
          type="number"
          min={0}
          max={254}
          value={p}
          onChange={(e) => setP(e.target.value)}
        />
        <div className="flex flex-wrap gap-2">
          <Button
            variant="outline"
            disabled={
              disabled ||
              p === '' ||
              !Number.isInteger(Number(p)) ||
              Number(p) < 0 ||
              Number(p) > 254
            }
            onClick={() => act(() => run('gain', { id: j.id, p: Number(p) }))}
          >
            设置关节 P
          </Button>
          <Button
            variant="outline"
            disabled={disabled}
            onClick={() => act(() => run('joint_mode', { id: j.id, mode: 'off' }))}
          >
            单颗卸力
          </Button>
        </div>
      </FieldGroup>
    </Panel>
  )
}

export function CalibrationPose({ session, saved }: SessionProps & { saved?: () => void }) {
  const { state, busy, run } = session
  const { act, confirm } = useFeedback()
  return (
    <div className="grid gap-4 lg:grid-cols-[1.15fr_1fr]">
      <div className="flex min-h-72">
        <PoseView angles={state?.reference} label="RL 标准站姿 · 含关节预设角度" />
      </div>
      <Panel
        title="按标准站姿重新校准"
        description="按需启用柔顺跟随，全部关节稳定至少 1 秒后采集。这里会扣除标准站姿的预设角度；新装机的全 0° 校准请使用初始化引导。"
      >
        <FieldGroup>
          <div className="flex flex-wrap gap-2">
            <Button
              disabled={!state?.active || busy}
              onClick={async () => {
                if (await confirm('按标准站姿重新校准？', '请确认实物与图中的 RL 标准站姿一致。本操作会扣除标准站姿的预设角度，再将零位写入舵机。'))
                  if (await act(async () => { await run('capture'); await run('save') }, '舵机零位、方向与限位已保存')) saved?.()
              }}
            >
              按标准站姿重新校准
            </Button>
            {state?.candidate && <Button
              variant="outline"
              disabled={!state?.active || busy}
              onClick={async () => {
                if (
                  await confirm(
                    '保存标准姿态与零位？',
                    '将根据采集结果计算模型零位并写入舵机。',
                  )
                )
                  if (await act(() => run('save'), '舵机零位、方向与限位已保存')) saved?.()
              }}
            >
              重试保存已采集零位
            </Button>}
          </div>
          {state?.saved && (
            <p className="break-all text-xs text-muted-foreground">已保存至 {state.saved}</p>
          )}
        </FieldGroup>
      </Panel>
    </div>
  )
}
export { ImuCalibration } from './ImuCalibration'
export function DebugNotices({ session }: SessionProps) {
  return (
    <>
      <Problem>{session.error}</Problem>
      <Problem>{session.state?.error}</Problem>
    </>
  )
}
