import { useEffect, useRef, useState } from 'react'
import { robot, useConnected } from '@/lib/api'
import type { Entry, Health, Policies, Policy } from '@/lib/model'
import { modelsForSlot, policyError, policySlots, trialSkill } from '@/lib/policy-slots'
import { preferences } from '@/lib/motion'
import { actionName } from '@/lib/action-name'
import { Joystick } from './Joystick'
import { Choice, Panel, Problem, useFeedback } from './StudioUI'
import { Button } from './ui/button'
import { Dialog, DialogContent, DialogDescription, DialogHeader, DialogTitle } from './ui/dialog'

interface PolicyBindingsProps {
  entries: Entry[]
  policies: Policies | null
  refresh: () => void
}

interface PolicyRowProps {
  policy: Policy
  entries: Entry[]
  enabled: boolean
  busy: boolean
  selection: string | null
  select: (path: string | null) => void
  trial: (slot: string) => void
}

function PolicyRow({ policy, entries, enabled, busy, selection, select, trial }: PolicyRowProps) {
  const ready = useConnected()
  const definition = policySlots.find(([slot]) => slot === policy.slot)
  const models = modelsForSlot(entries, policy.slot)
  const currentIsExternal = policy.available && policy.path && !models.some((model) => model.path === policy.path)
  return (
    <div className="flex flex-col gap-3 py-4 sm:flex-row sm:items-center">
      <div className="min-w-0 flex-1">
        <h3 className="text-sm font-medium">{definition?.[1] ?? policy.slot}</h3>
        <p className="text-xs text-muted-foreground">{definition?.[2]}</p>
        <Problem>{!selection ? `未指定${definition?.[1] ?? policy.slot}模型` : selection === policy.path ? policyError(policy.error) : undefined}</Problem>
      </div>
      <div className="flex items-center gap-2 sm:w-[28rem]">
        <div className="min-w-0 flex-1">
          <Choice label={(definition?.[1] ?? policy.slot) + '使用的模型'} compact value={selection ?? 'unspecified'} disabled={busy || !ready} onChange={(path) => select(path === 'unspecified' ? null : path)} options={[
            ['unspecified', '未指定模型'],
            ...(currentIsExternal ? [[policy.path!, policy.overridden ? '当前设备模型' : '使用项目默认模型'] as [string, string]] : []),
            ...models.map((model) => [model.path, actionName(model)] as [string, string]),
          ]} />
        </div>
        <Button size="sm" variant="outline" disabled={busy || !enabled || !ready || !policy.available || !policy.path || !!policy.error} onClick={() => trial(policy.slot)}>试运行</Button>
      </div>
    </div>
  )
}

interface TrialProps {
  slot: string
  close: () => void
}

function PolicyTrial({ slot, close }: TrialProps) {
  const owned = useRef(false)
  const epoch = useRef(0)
  const [active, setActive] = useState(false)
  const [busy, setBusy] = useState(false)
  const [prefs] = useState(preferences)
  const { act } = useFeedback()
  const name = policySlots.find(([key]) => key === slot)?.[1] ?? slot
  useEffect(() => {
    const stop = () => {
      ++epoch.current
      setActive(false)
      if (!owned.current) return
      owned.current = false
      robot.notify('robot.stop', {})
      robot.notify('robot.enable', { on: false })
    }
    window.addEventListener('blur', stop)
    window.addEventListener('studio-stop', stop)
    window.addEventListener('pagehide', stop)
    document.addEventListener('visibilitychange', stop)
    robot.addEventListener('connection', stop)
    const timer = setInterval(() => { if (owned.current && !robot.fresh()) stop() }, 250)
    return () => {
      stop()
      clearInterval(timer)
      window.removeEventListener('blur', stop)
      window.removeEventListener('studio-stop', stop)
      window.removeEventListener('pagehide', stop)
      document.removeEventListener('visibilitychange', stop)
      robot.removeEventListener('connection', stop)
    }
  }, [])
  async function start() {
    setBusy(true)
    const token = ++epoch.current
    const check = () => {
      if (epoch.current !== token || !owned.current || document.visibilityState !== 'visible') {
        robot.notify('robot.stop', {})
        robot.notify('robot.enable', { on: false })
        throw Error('试运行已取消。')
      }
    }
    const ok = await act(async () => {
      if (!robot.fresh()) throw Error('未收到最近 1.5 秒内的设备状态，无法试运行。')
      const health = await robot.request<Health>('robot.health')
      if (!(health.healthy || health.degraded)) throw Error(`设备暂不可运行：${health.reason ?? '设备健康检查未通过'}`)
      owned.current = true
      await robot.request('robot.enable', { on: true })
      check()
      const skill = trialSkill(slot)
      if (skill) await robot.request('robot.do', { skill })
      else await robot.request('robot.move', { vx: 0, vy: 0, vyaw: 0 })
      check()
    })
    if (!ok && owned.current) {
      owned.current = false
      robot.notify('robot.stop', {})
      robot.notify('robot.enable', { on: false })
    }
    setActive(ok)
    setBusy(false)
  }
  async function stop() {
    setActive(false)
    window.dispatchEvent(new Event('studio-stop'))
    await act(async () => {
      await robot.request('robot.stop')
      await robot.request('robot.enable', { on: false })
    })
  }
  return (
    <Dialog open onOpenChange={(open) => { if (!open) close() }}>
      <DialogContent>
        <DialogHeader><DialogTitle>试运行 · {name}</DialogTitle><DialogDescription>将驱动实物，请扶稳小鸭并留出运动空间。停止、关闭窗口或切出页面会关闭本次策略运行，不会自动卸力。</DialogDescription></DialogHeader>
        {slot === 'walk' ? <><p className="text-sm text-muted-foreground">启用后，用摇杆小幅试走。松手停止移动，速度上限为默认设置的 20%。</p><Joystick prefs={prefs} speed={Math.min(prefs.speed, 20)} enabled={active && !busy} /></> : <p className="text-sm text-muted-foreground">{slot === 'sitstand' ? '每次运行切换一次坐下 / 起立；停止不会自动恢复原姿态。' : slot === 'stand' ? '运行站立平衡策略，保持零移动指令。' : '按下开始后执行一次当前绑定的动作。'}</p>}
        <div className="flex gap-2"><Button disabled={busy || (active && ['walk', 'stand'].includes(slot))} onClick={() => void start()}>{active ? '再次运行' : '开始试运行'}</Button><Button variant="outline" onClick={() => void stop()}>停止</Button></div>
      </DialogContent>
    </Dialog>
  )
}

export function PolicyBindings({ entries, policies, refresh }: PolicyBindingsProps) {
  const [trial, setTrial] = useState<string | null>(null)
  const [draft, setDraft] = useState<Record<string, string | null>>({})
  const [busy, setBusy] = useState(false)
  const ready = useConnected()
  const { act, confirm } = useFeedback()
  const bindings = Object.fromEntries(policySlots.map(([slot]) => [slot,
    Object.hasOwn(draft, slot) ? draft[slot] : policies?.slots.find((policy) => policy.slot === slot && policy.available)?.path ?? null,
  ]))
  const changed = Object.keys(draft).some((slot) => draft[slot] !== (policies?.slots.find((policy) => policy.slot === slot)?.path ?? null))
  async function apply() {
    if (!(await confirm('确认应用全部策略绑定？', '请先停止运动并扶稳实物。整组模型会一起加载，未指定的可选动作将停用。'))) return
    setBusy(true)
    const ok = await act(async () => {
      if (!bindings.walk) throw Error('未指定行走模型')
      window.dispatchEvent(new Event('studio-stop'))
      await robot.request('robot.stop')
      try {
        await robot.request('robot.loadPolicy', { bindings })
      } catch (error) {
        throw Error(policyError(error instanceof Error ? error.message : String(error)))
      }
      for (let attempt = 0; attempt < 80; attempt++) {
        await new Promise((resolve) => setTimeout(resolve, 250))
        const report = await robot.request<Policies>('robot.policies')
        if (report.change_error) throw Error(policyError(report.change_error))
        if (policySlots.every(([slot]) => {
          const loaded = report.slots.find((policy) => policy.slot === slot)
          return loaded && loaded.path === bindings[slot] && (!bindings[slot] || !loaded.error)
        })) return
      }
      throw Error('绑定已提交，但尚未确认加载完成。请刷新后检查。')
    }, '全部策略绑定已更新。')
    if (ok) setDraft({})
    refresh()
    setBusy(false)
  }
  return (
    <Panel title="策略" description="先选择各项模型，再统一确认。未指定的可选动作不会影响其他策略运行；试运行会实际驱动小鸭。">
      {policies ? <div className="divide-y">{policies.slots.map((policy) => <PolicyRow key={policy.slot} policy={policy} entries={entries} enabled={policies.enabled && !changed} busy={busy} selection={bindings[policy.slot]} select={(path) => setDraft((current) => ({ ...current, [policy.slot]: path }))} trial={setTrial} />)}</div> : <p className="text-sm text-muted-foreground">等待读取设备策略…</p>}
      <div className="flex items-center justify-end gap-3">
        {changed && <p className="text-sm text-muted-foreground">有未确认的更改</p>}
        <Button disabled={!policies || !ready || busy} onClick={() => void apply()}>{busy ? '应用中…' : '确认'}</Button>
      </div>
      {policies && !policies.enabled && <p className="text-sm text-muted-foreground">设备未启用策略运行，暂时不能试运行。</p>}
      {trial && <PolicyTrial slot={trial} close={() => setTrial(null)} />}
    </Panel>
  )
}
