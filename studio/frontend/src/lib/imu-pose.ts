import type { ImuPose } from './commissioning'

// Same joint pose as duck-control::model::DEFAULT_POSITION; only the trunk rotates.
const angles = [0, -.0873, -.4579, -.0049, .453, .3491, .3491, 0, 0, 0, 0, .0873, .4579, .0049, -.453]
export function imuPoseView(pose: ImuPose) {
  const half = Math.PI / 8
  const orientation = pose === 'forward' ? [Math.cos(half), 0, Math.sin(half), 0]
    : pose === 'left' ? [Math.cos(half), -Math.sin(half), 0, 0] : [1, 0, 0, 0]
  return {
    angles,
    orientation,
    camera: { yaw: pose === 'forward' ? 0 : -Math.PI / 2, pitch: .12, zoom: 1 },
  }
}
