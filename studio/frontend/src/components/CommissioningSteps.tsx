import { Badge } from '@/components/ui/badge'
import { Panel } from './StudioUI'
import { ZeroOffsetEditor } from './ZeroOffsetEditor'
import type { DebugSession } from '@/lib/session'

interface StepProps { session: DebugSession; driver?: string }
interface ReferenceCaptureProps extends StepProps { start?: () => void }
export function ReferenceCapture({ session, driver = 'feetech1910', start }: ReferenceCaptureProps) {
  if (driver !== 'xl330') return <ZeroOffsetEditor session={session} start={start} />
  return <Panel title="XL330 使用预设零位" description="此舵机无需调整零位，可直接点击下一步；方向和限位仍可修改。"><Badge variant="secondary">沿用 XL330 预设零位</Badge></Panel>
}
