import { qRotate, type TfTree } from './tf'

export interface Point3 {
  x: number
  y: number
  z: number
}

/** 把 sourceFrame 下的点转换到 targetFrame；缺少 TF 时返回 null */
export function transformPoint(
  point: Point3,
  targetFrame: string,
  sourceFrame: string,
  tfTree: TfTree,
): Point3 | null {
  if (!targetFrame || !sourceFrame) return null
  if (targetFrame === sourceFrame) return { x: point.x, y: point.y, z: point.z }
  const tf = tfTree.lookup(targetFrame, sourceFrame)
  if (!tf) return null
  const r = qRotate(tf.q, [point.x, point.y, point.z])
  return {
    x: r[0] + tf.t[0],
    y: r[1] + tf.t[1],
    z: r[2] + tf.t[2],
  }
}

/** 水平投影多边形面积与周长（鞋带公式） */
export function polygonAreaPerimeter(points: Point3[]): { area: number; perimeter: number } {
  if (points.length < 2) return { area: 0, perimeter: 0 }
  let twice = 0
  let perimeter = 0
  for (let i = 0; i < points.length; i++) {
    const a = points[i]
    const b = points[(i + 1) % points.length]
    twice += a.x * b.y - b.x * a.y
    perimeter += Math.hypot(b.x - a.x, b.y - a.y)
  }
  return { area: Math.abs(twice) / 2, perimeter }
}
