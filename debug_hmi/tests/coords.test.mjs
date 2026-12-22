// 坐标转换与面积周长测试 (src/ros/coords.ts)
import { transformPoint, polygonAreaPerimeter } from './coords.mjs'
import { TfTree } from './tf.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}
function near(a, b, eps = 1e-6) {
  return Math.abs(a - b) <= eps
}

// base_link 在 map 下平移 (10, 20, 0) 并绕 Z 旋转 90°
{
  const tree = new TfTree()
  const s = Math.sin(Math.PI / 4)
  const c = Math.cos(Math.PI / 4)
  tree.ingest({
    transforms: [
      {
        header: { frame_id: 'map' },
        child_frame_id: 'base_link',
        transform: {
          translation: { x: 10, y: 20, z: 0 },
          rotation: { x: 0, y: 0, z: s, w: c },
        },
      },
    ],
  })
  const pMap = transformPoint({ x: 1, y: 0, z: 2 }, 'map', 'base_link', tree)
  assert(pMap && near(pMap.x, 10) && near(pMap.y, 21) && near(pMap.z, 2), `base->map transforms point (${pMap && pMap.x}, ${pMap && pMap.y})`)
  const pBase = transformPoint({ x: 10, y: 21, z: 2 }, 'base_link', 'map', tree)
  assert(pBase && near(pBase.x, 1) && near(pBase.y, 0) && near(pBase.z, 2), 'map->base is inverse transform')
  assert(transformPoint({ x: 0, y: 0, z: 0 }, 'unknown', 'map', tree) === null, 'missing TF returns null')
  assert(transformPoint({ x: 3, y: 4, z: 5 }, 'map', 'map', tree)?.x === 3, 'same frame identity')
}

// 多边形面积/周长（矩形 2x3）
{
  const square = [
    { x: 0, y: 0, z: 0 },
    { x: 2, y: 0, z: 0 },
    { x: 2, y: 3, z: 0 },
    { x: 0, y: 3, z: 0 },
  ]
  const r = polygonAreaPerimeter(square)
  assert(near(r.area, 6) && near(r.perimeter, 10), `polygon area/perimeter (${r.area}, ${r.perimeter})`)
  const tri = polygonAreaPerimeter([{ x: 0, y: 0, z: 0 }, { x: 4, y: 0, z: 0 }, { x: 0, y: 3, z: 0 }])
  assert(near(tri.area, 6), 'triangle area')
  assert(polygonAreaPerimeter([]).area === 0, 'empty polygon area 0')
}
