import { useEffect, useRef, useState } from 'react'
import { Copy, Download, Pause, Play, RotateCcw, Expand } from 'lucide-react'
import { Preview, parseMesh } from '@/lib/preview.js'
import { APPROVED_MOUTH_AXIS } from '@/lib/mouth-axis-approved.js'
import { makeMouthRig, updateMouthPivot, mouthAxisProfile, MOUTH_EDITOR_POSE } from '@/lib/mouth-axis.js'
import { Button } from '@/components/ui/button'
import { Badge } from '@/components/ui/badge'
import { Input } from '@/components/ui/input'
import { Slider } from '@/components/ui/slider'
import { Switch } from '@/components/ui/switch'
import { Textarea } from '@/components/ui/textarea'
import { Field, FieldGroup, FieldLabel } from '@/components/ui/field'
import { ToggleGroup, ToggleGroupItem } from '@/components/ui/toggle-group'
import { Panel, Problem, useFeedback } from '@/components/StudioUI'

type Point = [number, number, number]
type Rig = ReturnType<typeof makeMouthRig>
interface AxisControlProps { label: string; value: number; disabled: boolean; onChange: (value: number) => void }
function AxisControl({ label, value, disabled, onChange }: AxisControlProps) {
  const [draft, setDraft] = useState<string | null>(null)
  return <Field>
    <div className="flex items-center justify-between gap-3">
      <FieldLabel htmlFor={`axis-${label}`}>{label}（mm）</FieldLabel>
      <Input id={`axis-${label}`} aria-label={`轴心 ${label}`} density="compact" className="w-24" type="number" min={-100} max={100} step={.1}
        disabled={disabled} value={draft ?? Number(value.toFixed(2))} onBlur={() => setDraft(null)} onChange={event => {
          setDraft(event.target.value)
          const n = Number(event.target.value)
          if (event.target.value.trim() && Number.isFinite(n) && n >= -100 && n <= 100) onChange(n)
        }} />
    </div>
    <Slider aria-label={`轴心 ${label} 滑块`} min={-100} max={100} step={.1} value={[value]} disabled={disabled}
      onValueChange={values => { setDraft(null); onChange(values[0]) }} />
  </Field>
}

export function MouthAxis() {
  const canvas = useRef<HTMLCanvasElement>(null)
  const surface = useRef<HTMLDivElement>(null)
  const engine = useRef<Preview | null>(null)
  const rig = useRef<Rig | null>(null)
  const [loaded, setLoaded] = useState(false)
  const [error, setError] = useState('')
  const [point, setPoint] = useState<Point>([0, 0, 0])
  const [sign, setSign] = useState(1)
  const [playing, setPlaying] = useState(true)
  const [amplitude, setAmplitude] = useState(25)
  const [angle, setAngle] = useState(0)
  const [headOnly, setHeadOnly] = useState(true)
  const { notify } = useFeedback()
  useEffect(() => {
    document.title = '嘴部转轴定位 · 临时预览'
    const view = new Preview(canvas.current)
    engine.current = view
    view.maxZoom = 6
    view.axisLines = true
    let live = true
    async function load() {
      const [binaryResponse, namesResponse] = await Promise.all([fetch('/duck.bin'), fetch('/duck.parts.json')])
      if (!binaryResponse.ok || !namesResponse.ok) throw Error('请通过本地 UI 预览服务打开此页面，缺少模型名称映射')
      const [buffer, metadata] = await Promise.all([binaryResponse.arrayBuffer(), namesResponse.json()])
      const hash = [...new Uint8Array(await crypto.subtle.digest('SHA-256', buffer))].map(v => v.toString(16).padStart(2, '0')).join('')
      if (hash !== metadata.binary_sha256) throw Error('部件名称映射与模型版本不匹配')
      if (!live) return
      const setup = makeMouthRig(parseMesh(buffer), metadata)
      rig.current = setup
      view.model = setup.model
      view.pose([...MOUTH_EDITOR_POSE])
      view.highlightJoint(9)
      view.showRotation(1)
      view.visibleBodies = new Set([setup.headBody, setup.hingeBody])
      let initial: Point = [...APPROVED_MOUTH_AXIS.position_mm] as Point
      let direction = setup.axis.reduce((sum: number, x: number, i: number) => sum + x * APPROVED_MOUTH_AXIS.axis_parent[i], 0) < 0 ? -1 : 1
      try {
        const saved = JSON.parse(localStorage.getItem('studio.mouth-axis-editor.v1') || 'null')
        if (saved?.model_sha256 === hash && saved.position_mm?.length === 3 && saved.position_mm.every((x: number) => Number.isFinite(x) && Math.abs(x) <= 100)) {
          initial = saved.position_mm
          direction = saved.axis_sign === -1 ? -1 : 1
        }
      } catch { /* A malformed local draft does not replace the geometric starting point. */ }
      updateMouthPivot(setup, initial, direction)
      setPoint(initial); setSign(direction); setLoaded(true)
      view.focusJoint(9, { zoom: 3.2 })
    }
    void load().catch(cause => { if (live) setError(String(cause.message || cause)) })
    return () => { live = false; view.dispose(); engine.current = null; rig.current = null }
  }, [])
  useEffect(() => {
    if (!loaded || !rig.current) return
    updateMouthPivot(rig.current, point, sign)
    engine.current?.draw()
    try { localStorage.setItem('studio.mouth-axis-editor.v1', JSON.stringify({ model_sha256:rig.current.metadata.binary_sha256, position_mm:point, axis_sign:sign })) }
    catch { /* Export remains available when browser storage is disabled. */ }
  }, [loaded, point, sign])
  useEffect(() => {
    if (!loaded || !engine.current || !rig.current) return
    engine.current.visibleBodies = headOnly ? new Set([rig.current.headBody, rig.current.hingeBody]) : null
    engine.current.draw()
  }, [loaded, headOnly])
  useEffect(() => {
    const pose = [...MOUTH_EDITOR_POSE]
    pose[9] = angle * Math.PI / 180
    engine.current?.pose(pose)
  }, [angle, loaded])
  useEffect(() => {
    if (!playing) return
    let frame = 0
    const start = performance.now()
    const animate = (now: number) => {
      setAngle(amplitude * (1 - Math.cos(((now - start) % 3200) / 3200 * 2 * Math.PI)) / 2)
      frame = requestAnimationFrame(animate)
    }
    frame = requestAnimationFrame(animate)
    return () => cancelAnimationFrame(frame)
  }, [playing, amplitude])
  const profile = loaded && rig.current ? mouthAxisProfile(rig.current, point, sign) : null
  const json = profile ? JSON.stringify(profile, null, 2) : ''
  function viewSide(opposite = false) {
    const view = engine.current
    if (!view) return
    view.focusJoint(9, opposite ? { zoom:3.2, yaw:view.yaw + Math.PI, pitch:-view.pitch } : { zoom:3.2 })
  }
  async function copy() {
    try { await navigator.clipboard.writeText(json); notify('坐标已复制，可以直接发给我') }
    catch { notify('请在下方参数框中手动选择并复制', true) }
  }
  function download() {
    const url = URL.createObjectURL(new Blob([json], { type:'application/json' }))
    const link = document.createElement('a'); link.href = url; link.download = 'microduck-mouth-axis.json'; link.click()
    setTimeout(() => URL.revokeObjectURL(url), 1000)
  }
  return <main className="flex h-dvh min-h-0 flex-col gap-4 bg-background p-4 sm:p-6">
    <header className="flex shrink-0 flex-wrap items-center justify-between gap-3">
      <div><h1 className="text-xl font-semibold">嘴部转轴定位</h1><p className="mt-1 text-xs text-muted-foreground">调整轴心，观察开合，再把坐标发给我。</p></div>
      <Badge variant="secondary">临时预览 · 不连接设备</Badge>
    </header>
    <div className="grid min-h-0 flex-1 grid-rows-[minmax(220px,45%)_minmax(0,1fr)] gap-4 lg:grid-cols-[minmax(0,1fr)_360px] lg:grid-rows-1">
      <div ref={surface} className="relative isolate min-h-0 overflow-hidden rounded-3xl bg-stage">
        <canvas ref={canvas} className="absolute inset-0 size-full touch-none" aria-label="嘴部转轴三维预览，拖动旋转，滚轮缩放" />
        <Badge className="absolute left-4 top-4" variant="secondary">{angle.toFixed(1)}° · 橙线为转轴，十字为轴心</Badge>
        <div className="absolute inset-x-4 bottom-4 flex flex-wrap justify-between gap-2">
          <div className="flex gap-2">
            <Button size="sm" variant="secondary" disabled={!loaded} onClick={() => viewSide()}>沿轴观察</Button>
            <Button size="sm" variant="secondary" disabled={!loaded} onClick={() => viewSide(true)}>换一侧</Button>
          </div>
          <Button size="sm" variant="secondary" onClick={() => surface.current?.requestFullscreen()}><Expand data-icon="inline-start" />展开画面</Button>
        </div>
        {error && <p role="alert" className="absolute inset-x-4 top-1/3 text-sm text-destructive">{error}</p>}
      </div>
      <div className="flex min-h-0 flex-col gap-4 overflow-y-auto pr-1 [&>*]:shrink-0">
        <Panel title="轴心位置" description="相对头部 jaw_soft 坐标系，单位毫米。轴线与标准姿态下的颈部俯仰轴平行。">
          <FieldGroup>
            {(['X','Y','Z'] as const).map((label,i) => <AxisControl key={label} label={label} value={point[i]} disabled={!loaded}
              onChange={value => setPoint(old => old.map((x,j) => i === j ? value : x) as Point)} />)}
            <Button size="sm" variant="outline" disabled={!loaded} onClick={() => { setPoint([...APPROVED_MOUTH_AXIS.position_mm] as Point); setSign(rig.current!.axis.reduce((sum: number, x: number, i: number) => sum + x * APPROVED_MOUTH_AXIS.axis_parent[i], 0) < 0 ? -1 : 1) }}><RotateCcw data-icon="inline-start" />重置轴心</Button>
            <small className="text-xs text-muted-foreground">主旋转：jaw · 随动：jaw_soft<br />固定：soft_mouth_top</small>
          </FieldGroup>
        </Panel>
        <Panel title="开合动画">
          <FieldGroup>
            <div className="flex flex-wrap items-center gap-2">
              <Button size="sm" disabled={!loaded} onClick={() => setPlaying(v => !v)}>{playing ? <Pause data-icon="inline-start" /> : <Play data-icon="inline-start" />}{playing ? '暂停' : '播放'}</Button>
              <Button size="sm" variant="outline" disabled={!loaded} onClick={() => { setPlaying(false); setAngle(0) }}>归零</Button>
              <ToggleGroup type="single" variant="outline" spacing={0} size="sm" value={String(sign)} aria-label="动画方向" disabled={!loaded}
                onValueChange={value => { if (value) setSign(Number(value)) }}>
                <ToggleGroupItem value="1">正向</ToggleGroupItem><ToggleGroupItem value="-1">反向</ToggleGroupItem>
              </ToggleGroup>
            </div>
            <Field><FieldLabel>动画幅度 {amplitude}°</FieldLabel><Slider aria-label="动画幅度" min={1} max={45} step={1} value={[amplitude]} onValueChange={v => setAmplitude(v[0])} disabled={!loaded} /></Field>
            <Field><FieldLabel>手动角度 {angle.toFixed(1)}° · 0° 为原始姿态</FieldLabel><Slider aria-label="手动角度" min={-45} max={45} step={.1} value={[angle]} disabled={!loaded || playing} onValueChange={v => setAngle(v[0])} /></Field>
            <Field orientation="horizontal"><FieldLabel htmlFor="head-only">仅显示头部</FieldLabel><Switch id="head-only" checked={headOnly} onCheckedChange={setHeadOnly} /></Field>
          </FieldGroup>
        </Panel>
        <Panel title="坐标参数">
          <div className="flex flex-wrap gap-2"><Button size="sm" disabled={!loaded} onClick={copy}><Copy data-icon="inline-start" />复制坐标</Button><Button size="sm" variant="outline" disabled={!loaded} onClick={download}><Download data-icon="inline-start" />下载 JSON</Button></div>
          <Textarea aria-label="嘴部转轴坐标参数" readOnly value={json} rows={7} className="font-mono text-xs" />
          <Problem>{error}</Problem>
        </Panel>
      </div>
    </div>
  </main>
}
