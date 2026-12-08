import { useRef, useState } from 'react'
import { Button } from '@/components/ui/button'
import { Tabs, TabsList, TabsTrigger } from '@/components/ui/tabs'
import { Skeleton } from '@/components/ui/skeleton'
import { Heading, useFeedback } from '@/components/StudioUI'
import {
  DebugNotices,
  DebugToolbar,
  ImuCalibration,
} from '@/components/DebugControls'
import { JointGuide, type JointGuideHandle } from '@/components/JointGuide'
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
  const { state, run } = session
  const [page, setPage] = useState(initial === 'calibration' ? 'calibration' : 'debug')
  const { act } = useFeedback()
  const guide = useRef<JointGuideHandle>(null)
  const scan = (
    <Button
      variant="outline"
      disabled={!state?.active}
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
            title={page === 'debug' ? '让每个关节，就位。' : '校准小鸭的身体姿态。'}
          >
            {page === 'debug'
              ? '回读关节，调整保持力度，逐一检查运动。'
              : '按图示摆放整只鸭子，校准身体 IMU。'}
          </Heading>
          <Tabs value={page} onValueChange={setPage}>
            <TabsList>
              <TabsTrigger value="debug">舵机调整</TabsTrigger>
              <TabsTrigger value="calibration">IMU 调整</TabsTrigger>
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
        <fieldset disabled={!state.active} inert={!state.active || undefined} className="flex min-w-0 flex-col gap-4">
          {!settingsOnly && page === 'calibration' ? (
            <ImuCalibration session={session} />
          ) : <>
            <JointGuide ref={guide} session={session} driver={info?.active_driver} actions={<>
              <Button variant="outline" disabled={!state.active} onClick={() => guide.current?.resetSelected()}>重置</Button>
              <Button disabled={!state.active} onClick={() => act(async () => {
                if (guide.current) await guide.current.saveSelected()
              }, '当前舵机设置已保存')}>保存设置</Button>
            </>} />
          </>}

        </fieldset>
      )}
    </div>
  )
}
