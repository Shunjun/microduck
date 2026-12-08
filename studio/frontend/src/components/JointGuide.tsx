import { forwardRef, useEffect, useImperativeHandle, useRef, useState, type ReactNode } from 'react'
import { Check } from 'lucide-react'
import { toast } from 'sonner'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { Slider } from '@/components/ui/slider'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import { Choice, Panel, Problem } from './StudioUI'
import { PoseView } from './PoseView'
import { JointModeControl } from './JointModeControl'
import { Separator } from '@/components/ui/separator'
import { Field, FieldGroup, FieldLabel } from '@/components/ui/field'
import { JointLimitFields } from './JointLimitFields'
import { labels, jointDisplayOrder } from '@/lib/motion'
import { angleForTicks, ticksForAngle, presetAngles, limitDraftFromAngles } from '@/lib/joint-limits'
import { guideJoint, saveGuideJoints, fineTuneTarget, fineTuneBase, fineTunePreview, resetGuideJoint, type ServoGuideDraft, type ServoGuideDrafts } from '@/lib/servo-guide'
import { offsetSender } from '@/lib/offset-sender'
import type { DebugSession } from '@/lib/session'
import type { DebugState } from '@/lib/model'

export interface JointGuideHandle { save: () => Promise<DebugState>; saveSelected: () => Promise<DebugState>; resetSelected: () => void }
interface JointGuideProps { session: DebugSession; driver?: string; onReadyChange?: (ready: boolean) => void; actions?: ReactNode }
interface ServoCardProps {
  session: DebugSession
  index: number
  view: ReturnType<typeof guideJoint>
  update: (draft: ServoGuideDraft) => void
  move: (degrees: number) => void
  focus: () => void
  actions?: ReactNode
  offsetValue: string
  offsetEnabled: boolean
  offsetRange: [number,number]
  adjustOffset: (value: number) => void
}
function ServoCard({ session, index, view: j, update, move, focus, actions, offsetValue, offsetEnabled, offsetRange, adjustOffset }: ServoCardProps) {
  const { state, fresh } = session
  const [target, setTarget] = useState<string | null>(null)
  const [drag, setDrag] = useState<number | null>(null)
  const [offsetInput,setOffsetInput] = useState<string|null>(null)
  const reading = state?.readings.find(r => r.id === j.joint.id)
  const mode = state?.joint_states.find(r => r.id === j.joint.id)?.mode
  const angle = reading?.ticks == null ? null : angleForTicks(reading.ticks-j.delta,j.reference,j.referenceDegrees,j.sign)
  const disabled = !state?.active || !fresh || !!reading?.error || angle == null
  const moveDisabled = disabled || mode === 'off' || !j.previewValid
  const value = target ?? (angle == null ? '' : angle.toFixed(2))
  const requested = value.trim() === '' ? NaN : Number(value)
  const targetValid = Number.isFinite(requested) && requested >= j.angles[0] && requested <= j.angles[1]
  const load = reading?.load_raw
  const loadPercent = load == null ? '—' : `${((load & 1023) / 10 * (load & 1024 ? -1 : 1)).toFixed(1)}%`
  const info = [
    ['零位偏移',reading?.offset_ticks ?? j.joint.offset_ticks ?? '—'],
    ['零位刻度',j.joint.zero_ticks ?? '—'],
    ['当前位置',reading?.ticks ?? '—'],
    ['当前角度',angle == null ? '—' : `${angle.toFixed(2)}°`],
    ['P / 电压',`${reading?.p ?? '—'} / ${reading?.voltage?.toFixed(1) ?? '—'} V`],
    ['温度 / 负载',`${reading?.temperature ?? '—'} °C / ${loadPercent}`],
  ]
  return <article className="min-w-0 rounded-xl border bg-card p-3" onFocusCapture={focus} onPointerDownCapture={focus}>
    <h3 className="mb-2 text-sm font-semibold">{labels[index]} <span className="ml-1 font-mono text-xs font-normal text-muted-foreground">ID {j.joint.id}</span></h3>
    <section aria-label={`${labels[index]}舵机信息`}>
      <h4 className="mb-2 text-sm font-semibold">舵机信息</h4>
      <dl className="grid grid-cols-3 gap-x-2 gap-y-1.5 text-xs">{info.map(([label,value])=><div key={label} className="min-w-0"><dt className="text-muted-foreground">{label}</dt><dd className="mt-0.5 truncate font-mono tabular-nums" title={String(value)}>{value}</dd></div>)}</dl>
    </section>
    <Separator className="my-3" />
    <section aria-label={`${labels[index]}位置预览`} className="flex flex-col gap-2">
      <h4 className="text-sm font-semibold">位置预览</h4>
      <Slider className="py-2" aria-label={`${labels[index]}位置调节`} min={j.previewValid?j.angles[0]:-180} max={j.previewValid?j.angles[1]:180} step={0.1}
        value={[drag ?? (j.previewValid ? Math.min(j.angles[1],Math.max(j.angles[0],angle??0)) : 0)]} disabled={moveDisabled}
        onValueChange={([v])=>{if(v!=null){setDrag(v);move(v)}}} onValueCommit={()=>setDrag(null)} />
      <div className="flex flex-wrap items-center justify-between gap-2">
        <form className="flex items-center gap-1" onSubmit={e=>{e.preventDefault();if(!moveDisabled&&targetValid){move(requested);setTarget(null)}}}>
          <Input aria-label={`${labels[index]}目标角度`} density="compact" type="text" inputMode="decimal" className="w-18" value={value} disabled={disabled}
            onChange={e=>setTarget(e.target.value)} /><span className="text-xs">°</span>
          <Button aria-label={`${labels[index]}前往目标角度`} type="submit" variant="outline" size="icon-xs" disabled={moveDisabled||!targetValid}><Check /></Button>
        </form>
        <JointModeControl session={session} id={j.joint.id} label={labels[index]} compact />
      </div>
    </section>
    <Separator className="my-3" />
    <section aria-label={`${labels[index]}参数设置`} className="flex flex-col gap-3">
      <h4 className="text-sm font-semibold">参数设置</h4>
      <FieldGroup className="grid grid-cols-[minmax(0,1fr)_auto] items-start gap-4">
        <Field>
          <FieldLabel htmlFor={`offset-${j.joint.id}`}>零位偏移（刻度）</FieldLabel>
          <div className="flex items-center gap-3">
          <Slider aria-label={`${labels[index]}零位偏移调节`} min={offsetRange[0]} max={offsetRange[1]} step={1}
            value={[Math.max(offsetRange[0],Math.min(offsetRange[1],Number(offsetValue)||0))]}
            disabled={!offsetEnabled||disabled} onValueChange={([value])=>{
              if(value!=null){setOffsetInput(null);adjustOffset(value)}
            }} />
          <form className="flex shrink-0 items-center gap-2" onSubmit={e=>{
            e.preventDefault()
            const value=Number(offsetInput??offsetValue)
            if ((offsetInput??offsetValue).trim()!=='' && Number.isInteger(value) && Math.abs(value)<=4095) {
              adjustOffset(value);setOffsetInput(null)
            }
          }}>
            <Input id={`offset-${j.joint.id}`} aria-label={`${labels[index]}零位偏移`} density="compact" type="text" inputMode="numeric" className="w-24"
              value={offsetInput??offsetValue} disabled={!offsetEnabled||disabled} onChange={e=>setOffsetInput(e.target.value)} />
            <Button size="icon-xs" variant="outline" type="submit" aria-label={`预览${labels[index]}零位偏移`}
              disabled={!offsetEnabled||disabled||(offsetInput??offsetValue).trim()===''||!Number.isInteger(Number(offsetInput??offsetValue))||Math.abs(Number(offsetInput??offsetValue))>4095}><Check /></Button>
            {!offsetEnabled && <small className="text-xs text-muted-foreground">XL330 使用固定零位</small>}
          </form>
          </div>
        </Field>

      <Field className="w-auto">
        <FieldLabel>安装方向</FieldLabel>
        <ToggleGroup aria-label={`${labels[index]}安装方向`} type="single" variant="outline" size="sm" spacing={0}
          disabled={!state?.active} value={String(j.installation)} onValueChange={v=>{if(v==='1'||v==='-1')update({installation:v==='1'?1:-1})}}>
          <ToggleGroupItem value="1">正向</ToggleGroupItem><ToggleGroupItem value="-1">反向</ToggleGroupItem>
        </ToggleGroup>
      </Field>
      </FieldGroup>

      <FieldGroup className="gap-3">
      <div className="[&_[data-slot=field]]:gap-1 [&_small]:text-[10px]">
        <JointLimitFields jointId={j.joint.id} draft={j.limitsDraft} ticks={j.ticks} disabled={!state?.active}
          moveEnabled={[!moveDisabled,!moveDisabled]}
          onChange={(endpoint,value)=>{const limits:[string,string]=[...j.limitsDraft];limits[endpoint]=value;update({limits})}}
          onMove={endpoint=>move(j.angles[endpoint])} />
      </div>
        <Field orientation="horizontal">
          <FieldLabel htmlFor={`ceiling-${j.joint.id}`}>输出上限</FieldLabel>
          <Input id={`ceiling-${j.joint.id}`} aria-label={`${labels[index]}输出上限百分比`} density="compact" type="text" inputMode="decimal" className="ml-auto w-20"
            value={j.output} disabled={!state?.active} onChange={e=>update({output:e.target.value})} /><span className="text-xs">%</span>
        </Field>
      <div className="flex justify-end"><Button size="xs" variant="ghost" disabled={!state?.active}
        onClick={()=>update({limits:limitDraftFromAngles(presetAngles(index))})}>重置限位</Button></div>
      </FieldGroup>
      <Problem>{reading?.error}</Problem>
      {actions && <div className="flex justify-end gap-2">{actions}</div>}
    </section>
  </article>
}
export const JointGuide = forwardRef<JointGuideHandle,JointGuideProps>(function JointGuide({session,driver='feetech1910',onReadyChange,actions},ref) {
  const {state,fresh,run}=session
  const [drafts,setDrafts]=useState<ServoGuideDrafts>({})
  const [sending,setSending]=useState(false)
  const [resetVersions,setResetVersions]=useState<Record<number,number>>({})
  const [selected,setSelected]=useState<number>(jointDisplayOrder[0])
  const latest=useRef({state,fresh,drafts,driver})
  latest.current={state,fresh,drafts,driver}
  const sender=useRef<ReturnType<typeof offsetSender>|null>(null)
  useEffect(()=>{
    const queue=offsetSender(async(id,ticks)=>{
      const current=latest.current
      if(!current.state?.active||!current.fresh)throw Error('请先开启调试并等待读数')
      return run('move_to_limit',{id,ticks,min_ticks:0,max_ticks:4095})
    },setSending,error=>toast.error(error instanceof Error?error.message:String(error)))
    sender.current=queue
    return()=>{queue.close();sender.current=null}
  },[run,state?.active])
  const views=state?.settings.map((_,i)=>guideJoint(state,i,driver,drafts))??[]
  const ready=!!state?.active&&fresh&&views.length===15&&!sending&&!state.joint_states.some(j=>j.mode==='moving')
  useEffect(()=>onReadyChange?.(ready),[ready,onReadyChange])
  useImperativeHandle(ref,()=>{
    async function save(selectedId?:number) {
      if(!state)throw Error('等待读取舵机状态')
      if((selectedId==null?sending:sender.current?.pendingFor(selectedId))||state.joint_states.some(j=>(selectedId==null||j.id===selectedId)&&j.mode==='moving'))throw Error('请等待位置预览请求完成后保存')
      const result=await saveGuideJoints(state,driver,drafts,run,selectedId)
      setDrafts(current=>Object.fromEntries(Object.entries(current).filter(([key,value])=>
        selectedId!=null&&Number(key)!==selectedId || value!==drafts[Number(key)])))
      return result
    }
    return {
      save:()=>save(),
      saveSelected:()=>{
        const id=state?.settings[selected]?.id
        if(id==null)return Promise.reject(Error('等待读取当前舵机'))
        return save(id)
      },
      resetSelected:()=>{
        if(!state)return
        const id=state.settings[selected].id
        try {
          const reset=resetGuideJoint(state,drafts,id,!!sender.current?.pendingFor(id))
          sender.current?.cancel(id)
          setDrafts(reset.drafts)
          setResetVersions(old=>({...old,[id]:(old[id]??0)+1}))
          if(reset.target!=null)sender.current?.push(id,reset.target)
        }catch(error){toast.error(error instanceof Error?error.message:String(error))}
      },
    }
  },[state,driver,drafts,run,sending,selected])
  if(!state||(!state.reference_ticks&&state.calibration_required&&driver!=='xl330'))return <Panel title="请先暂存模型零位"><p>返回上一步，先完成零位调节。</p></Panel>
  const angles=views.map((j,i)=>{const ticks=state.readings.find(r=>r.id===state.settings[i].id)?.ticks;return ticks==null?state.reference[i]:angleForTicks(ticks-j.delta,j.reference,j.referenceDegrees,j.sign)*Math.PI/180})
  return <div className="grid min-w-0 items-start gap-4 lg:grid-cols-2">
    <div className="flex min-h-96 lg:sticky lg:top-4 lg:h-[min(76vh,52rem)]"><PoseView angles={angles} selectedJoint={selected} focusSelected label="舵机位置 · 实时预览" /></div>
    <Panel title="舵机信息与调整" description={actions ? "保存或重置仅针对当前选中的舵机。" : "未设置的方向使用正向，限位预填仿真值。可直接下一步统一暂存，需要时再调整。"}>
      <div className="flex min-w-0 flex-col gap-3">
        <Choice label="选择舵机" value={String(selected)} onChange={value=>setSelected(Number(value))}
          options={jointDisplayOrder.map(i=>[String(i),`${labels[i]} · ID ${state.settings[i].id}`])} />
        <ServoCard key={`${state.settings[selected].id}:${resetVersions[state.settings[selected].id]??0}`} session={session} index={selected} view={views[selected]}
          update={change=>setDrafts(old=>({...old,[state.settings[selected].id]:{...old[state.settings[selected].id],...change}}))}
          move={value=>{
            const j=views[selected]
            const base=ticksForAngle(value,j.reference,j.referenceDegrees,j.sign)
            try {
              const ticks=fineTuneTarget(base,j.hardwareOffset??0,j.offset??0)
              setDrafts(old=>({...old,[j.joint.id]:{...old[j.joint.id],previewBase:base,previewGoal:ticks,previewApplied:true}}))
              sender.current?.push(j.joint.id,ticks)
            }
            catch(error){toast.error(error instanceof Error?error.message:String(error))}
          }} focus={()=>setSelected(selected)} actions={actions}
          offsetValue={drafts[state.settings[selected].id]?.offset??String(views[selected].hardwareOffset??'')}
          offsetEnabled={driver==='feetech1910'}
          offsetRange={(()=>{
            const j=views[selected]
            try {
              const base=fineTuneBase(state,j.joint.id,drafts[j.joint.id],!!sender.current?.pendingFor(j.joint.id))
              return [Math.max(-4095,(j.hardwareOffset??0)-base),Math.min(4095,(j.hardwareOffset??0)+4095-base)] as [number,number]
            }catch{return [-4095,4095] as [number,number]}
          })()}
          adjustOffset={offset=>{
            const j=views[selected]
            if(j.hardwareOffset==null)return
            try {
              const preview=fineTunePreview(state,j.joint.id,drafts[j.joint.id]??{},offset,!!sender.current?.pendingFor(j.joint.id))
              setDrafts(old=>({...old,[j.joint.id]:preview.draft}))
              if(preview.target!=null)sender.current?.push(j.joint.id,preview.target)
            }catch(error){toast.error(error instanceof Error?error.message:String(error))}
          }} />
      </div>
    </Panel>
  </div>
})
