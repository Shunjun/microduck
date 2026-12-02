import { useState } from 'react'
import { Button } from '@/components/ui/button'
import { Tabs, TabsList, TabsTrigger } from '@/components/ui/tabs'
import { Skeleton } from '@/components/ui/skeleton'
import { Heading, useFeedback } from '@/components/StudioUI'
import {
  CalibrationPose,
  DebugNotices,
  DebugToolbar,
  ImuCalibration,
  JointEditor,
  JointTable,
} from '@/components/DebugControls'
import { PoseView } from '@/components/PoseView'
import { debugPose } from '@/lib/calibration'
import { useDebug, useHardware } from '@/lib/session'

export function DebugPage({
  settingsOnly = false,
  initial = 'debug',
}: {
  settingsOnly?: boolean
  initial?: string
}) {
  const session = useDebug()
  const { info } = useHardware()
  const { state, run, busy } = session
  const [selected, setSelected] = useState(0)
  const [page, setPage] = useState(initial === 'calibration' ? 'calibration' : 'debug')
  const { act } = useFeedback()
  const pose = state ? debugPose(state, session.fresh) : null
  const scan = (
    <Button
      variant="outline"
      disabled={!state?.active || busy}
      onClick={() => act(() => run('scan'), '舵机回读已刷新')}
    >
      检查全部关节
    </Button>
  )
  return (
    <div className="flex min-w-0 flex-col gap-4">
      {!settingsOnly && (
        <>
          <Heading
            section="硬件调试 / HD1910"
            title={page === 'debug' ? '让每个关节，就位。' : '把现在，定义为零位。'}
          >
            {page === 'debug'
              ? '回读关节，调整保持力度，逐一检查运动。'
              : '对照固定姿态摆正实物，保存属于这只鸭子的零位。'}
          </Heading>
          <Tabs value={page} onValueChange={setPage}>
            <TabsList>
              <TabsTrigger value="debug">舵机调试</TabsTrigger>
              <TabsTrigger value="calibration">零位 / IMU 标定</TabsTrigger>
            </TabsList>
          </Tabs>
        </>
      )}
      <div className="flex flex-wrap items-center justify-between gap-2">
        <DebugToolbar session={session} />
        {scan}
      </div>
      <DebugNotices session={session} />
      {state && !state.active && <p role="status" className="text-sm text-muted-foreground">请先开启调试模式，下方功能当前不可用。</p>}
      {!state && !session.error && <Skeleton className="h-36 w-full" />}
      {state && (
        <fieldset disabled={!state.active || busy} inert={!state.active || undefined} className="flex min-w-0 flex-col gap-4 disabled:opacity-60">
          {!settingsOnly &&
            (page === 'calibration' ? (
              <>
                <CalibrationPose session={session} />
                <ImuCalibration session={session} />
              </>
            ) : (
              <div className="flex min-h-80">
                <PoseView angles={pose?.angles} label={pose?.label || '等待读数'} />
              </div>
            ))}
          {!settingsOnly && state.settings[selected] && (
            <JointEditor
              key={
                state.settings[selected].id +
                '/' +
                (state.readings.some((r) => r.id === state.settings[selected].id && r.ticks != null)
                  ? 'sample'
                  : 'waiting')
              }
              session={session}
              index={selected}
              onIndex={setSelected}
            />
          )}
          <JointTable
            driver={info?.active_driver}
            session={session}
            selected={settingsOnly ? undefined : selected}
            onSelect={settingsOnly ? undefined : setSelected}
          />
        </fieldset>
      )}
    </div>
  )
}
