// Solid 3D arc and cone, in the selected joint's pre-rotation coordinate frame.
const add = (a, b) => a.map((x, i) => x + b[i])
const scale = (a, n) => a.map(x => x * n)
const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0)
const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
const unit = a => scale(a, 1 / Math.hypot(...a))

export function rotationArrow(axis, direction, { radius = .04, offset = .028, radial } = {}) {
  if (!direction || axis.length !== 3 || !axis.every(Number.isFinite) || Math.hypot(...axis) < 1e-9) return null
  const n = unit(axis)
  const projected = radial && add(radial, scale(n, -dot(radial, n)))
  const u = projected && Math.hypot(...projected) > 1e-6 ? unit(projected)
    : unit(cross(Math.abs(n[2]) < .9 ? [0, 0, 1] : [0, 1, 0], n))
  const v = cross(n, u)
  const center = scale(n, offset)
  const sign = Math.sign(direction), sweep = Math.PI * 4 / 3
  const at = theta => add(center, scale(add(scale(u, Math.cos(theta)), scale(v, Math.sin(theta))), radius))
  const sides = 12, segments = 56, thickness = .0025
  const data = []
  const triangle = (a, b, c) => {
    const normal = unit(cross(add(b, scale(a, -1)), add(c, scale(a, -1))))
    for (const point of [a, b, c]) data.push(...point, ...normal)
  }
  const ring = (theta, beta) => {
    const outward = add(scale(u, Math.cos(theta)), scale(v, Math.sin(theta)))
    return add(at(theta), scale(add(scale(outward, Math.cos(beta)), scale(n, Math.sin(beta))), thickness))
  }
  for (let i = 0; i < segments; i++) {
    const a = -sign * sweep * (1 - i / segments), b = -sign * sweep * (1 - (i + 1) / segments)
    for (let k = 0; k < sides; k++) {
      const x = 2*Math.PI*k/sides, y = 2*Math.PI*(k+1)/sides
      const p = ring(a, x), q = ring(a, y), r = ring(b, x), s = ring(b, y)
      triangle(p, r, q); triangle(q, r, s)
    }
  }
  // The cone ends on the camera-facing part of the arc, in the signed tangent direction.
  const head = at(0), tangent = scale(v, sign), tip = add(head, scale(tangent, .014))
  const side = cross(tangent, n)
  for (let k = 0; k < sides; k++) {
    const point = beta => add(head, scale(add(scale(n, Math.cos(beta)), scale(side, Math.sin(beta))), .007))
    const a = point(2*Math.PI*k/sides), b = point(2*Math.PI*(k+1)/sides)
    triangle(a, b, tip); triangle(head, b, a)
  }
  return { vertices: new Float32Array(data), head, tip, axis: n, offset }
}
