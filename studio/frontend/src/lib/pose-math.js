// Shared rigid transforms; independent of rendering and visual joint definitions.
const add = (a, b) => a.map((v, i) => v + b[i])
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
]
export const rotateVector = (q, v) => {
  const t = cross(q.slice(1), v).map((x) => 2 * x)
  return add(
    v,
    add(
      t.map((x) => q[0] * x),
      cross(q.slice(1), t),
    ),
  )
}
const mul = (a, b) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
]
export const composePose = (a, b) => ({ p: add(a.p, rotateVector(a.q, b.p)), q: mul(a.q, b.q) })
export function bodyPoses(bodies, angles, orientation) {
  const poses = [], frames = []
  for (const body of bodies) {
    let frame = { p: body.p, q: body.q }
    if (body.parent < 0 && orientation) frame.q = mul(orientation, frame.q)
    if (body.parent >= 0) frame = composePose(poses[body.parent], frame)
    frames.push(frame)
    let pose = frame
    if (body.joint >= 0) {
      const angle = angles[body.joint] || 0, sine = Math.sin(angle / 2)
      pose = composePose(frame, { p: [0, 0, 0], q: [Math.cos(angle / 2), ...body.axis.map(x => x * sine)] })
    }
    poses.push(pose)
  }
  return { poses, frames }
}
