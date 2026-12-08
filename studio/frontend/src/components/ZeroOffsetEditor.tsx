import { useEffect, useRef, useState } from 'react'
import { Check, RotateCcw } from 'lucide-react'
import { toast } from 'sonner'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Slider } from '@/components/ui/slider'
import { Separator } from '@/components/ui/separator'
import { Field, FieldGroup, FieldLabel } from '@/components/ui/field'
import { Panel, useFeedback } from './StudioUI'
import { PoseView } from './PoseView'
import { labels, jointDisplayOrder } from '@/lib/motion'
import { offsetTarget, offsetRange, parseOffset } from '@/lib/zero-offsets'
import { offsetSender } from '@/lib/offset-sender'
import type { ZeroOffsetJoint } from '@/lib/model'
import type { DebugSession } from '@/lib/session'

const MODEL_ZERO_ANGLES = Array(15).fill(0)

interface ZeroOffsetEditorProps {
  session: DebugSession
  start?: () => void
}
export function ZeroOffsetEditor({ session, start }: ZeroOffsetEditorProps) {
  const { state, fresh, run } = session
  const { act, confirm } = useFeedback()
  const [index, setIndex] = useState<number>(jointDisplayOrder[0])
  const [drafts, setDrafts] = useState<Record<number, string>>({})
  const [sending, setSending] = useState(false)
  const sender = useRef<ReturnType<typeof offsetSender> | null>(null)
  useEffect(() => {
    const queue = offsetSender((id, offset) => run('zero_offset_preview', { id, offset }), setSending,
      error => toast.error(error instanceof Error ? error.message : String(error)))
    sender.current = queue
    return () => { queue.close(); sender.current = null }
  }, [run])
  const editor = state?.zero_offset_editor
  const editing = !!editor && !!state?.active && !!state.reference_prepared
  const ready = editing && fresh
  const unsent = !!editor?.some(j => drafts[j.id] != null && parseOffset(drafts[j.id]) !== j.candidate_offset)
  function move(joint: ZeroOffsetJoint, candidate: number) {
    if (!ready) return
    try {
      offsetTarget(joint, candidate)
      setDrafts(old => ({ ...old, [joint.id]: String(candidate) }))
      sender.current?.push(joint.id, candidate)
    } catch (error) { toast.error(error instanceof Error ? error.message : String(error)) }
  }
  return <div className="grid items-stretch gap-4 xl:grid-cols-2">
    <div className="flex min-h-96"><PoseView angles={MODEL_ZERO_ANGLES} selectedJoint={index} focusSelected label="模型全关节 0° · 请调整实物与此姿态一致" /></div>
    <Panel title="调节舵机零位偏移" description="拖动滑块直接移动；输入数值后按回车或点 ✓ 确认。全部调好后暂存零位，完成标定时才永久保存。">
      <FieldGroup className="gap-3">
        {!editing && <Button size="sm" disabled={sending || !state} onClick={() => { setDrafts({}); start?.() }}>开始调节</Button>}
        {editor && editing && <>
          <div><FieldGroup className="gap-0" aria-label="舵机零位偏移列表">
            {jointDisplayOrder.map(i => {
              const joint = editor[i]
              const reading = state?.readings.find(r => r.id === joint.id)
              const value = drafts[joint.id] ?? String(joint.candidate_offset)
              const offset = parseOffset(value)
              const range = offsetRange(joint)
              let target: number | null = null
              try { target = offsetTarget(joint, offset) } catch { /* Preserve partial input until confirmation. */ }
              const disabled = !ready || !!reading?.error
              const sliderLabel = `zero-offset-${joint.id}`
              return <Field key={joint.id} className="gap-0" onFocusCapture={() => setIndex(i)} onPointerDown={() => setIndex(i)}>
                <form className="grid grid-cols-[minmax(0,1fr)_4.5rem_auto_auto] items-center gap-2 py-1.5 sm:grid-cols-[6.5rem_minmax(4rem,1fr)_4.5rem_auto_auto]" onSubmit={event => { event.preventDefault(); move(joint, offset) }}>
                  <div className="col-span-4 flex items-center justify-between gap-2 sm:col-span-1 sm:block">
                    <FieldLabel id={sliderLabel}>{labels[i]}</FieldLabel>
                    <small className="block text-xs text-muted-foreground">{joint.id} · 当前 {reading?.ticks ?? '—'}</small>
                  </div>
                  <Slider aria-labelledby={sliderLabel} min={range[0]} max={range[1]} step={1}
                    value={[Number.isFinite(offset) ? Math.max(range[0], Math.min(range[1], offset)) : joint.candidate_offset]}
                    disabled={disabled} onValueChange={values => move(joint, values[0])} />
                  <Input aria-label={`${labels[i]}候选零位偏移`} title={`目标 ${target ?? '—'} 刻度`} density="compact" type="text" inputMode="numeric" value={value}
                    disabled={disabled} onChange={event => setDrafts(old => ({ ...old, [joint.id]: event.target.value }))} />
                  <Button aria-label={`确认${labels[i]}偏移`} title="确认输入并移动" type="submit" size="icon-sm" variant="outline" disabled={disabled || target == null}><Check /></Button>
                  <Button aria-label={`${labels[i]}回到起点`} title="回到本次调节起点" type="button" size="icon-xs" variant="ghost" disabled={disabled} onClick={() => move(joint, joint.initial_offset)}><RotateCcw /></Button>
                </form>
                <Separator />
              </Field>
            })}
          </FieldGroup></div>
          {!sending && unsent && <p className="text-xs text-muted-foreground">有未确认的输入，请按回车或点 ✓ 后保存。</p>}
          <Button size="sm" className="self-end" disabled={!ready || sending || state?.moving || unsent} onClick={async () => {
            if (await confirm('暂存全部舵机零位？', '请确认实物与模型全 0° 姿态一致。候选偏移将应用到舵机 RAM 并暂存到主控，保持当前保持／卸力状态；完成标定时才写入掉电保存配置。')) {
              if (await act(() => run('zero_offsets_save'), '零位已暂存并应用到舵机 RAM，尚未永久写入')) setDrafts({})
            }
          }}>暂存零位</Button>
        </>}
      </FieldGroup>
    </Panel>
  </div>
}
