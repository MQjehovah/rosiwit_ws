import { File } from 'node:buffer'
import * as mapFile from './mapFile.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

function near(a, b, eps = 3e-3) {
  return Math.abs(a - b) <= eps
}

// 最小 xzmap：mm / mrad，关键帧局部点
const json = JSON.stringify({
  map_name: 'unit',
  points_size: 3,
  key_frame_size: 2,
  kf_frame_poses: [
    { key_frame_id: 1, x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 },
    // 1571 mrad ≈ 90.0°：验证 yaw 是毫弧度而不是毫度
    { key_frame_id: 2, x: 1000, y: 2000, z: 0, roll: 0, pitch: 0, yaw: 1571 },
  ],
  key_frame_points: [
    { key_frame_id: 1, key_frame_point: [{ x: 1000, y: 2000, z: 3000 }] },
    {
      key_frame_id: 2,
      key_frame_point: [
        { x: 1000, y: 0, z: 0 },
        { x: 0, y: 1000, z: 0 },
      ],
    },
  ],
})

const m = mapFile.parseXzmapText(json, 'unit.xzmap')
assert(m.count === 3, `count (${m.count})`)
assert(m.positions.length === 9, 'positions length')
assert(m.intensity === null, 'xzmap has no intensity')
assert(m.frame === 'map', `frame (${m.frame})`)
assert(m.name === 'unit.xzmap', `name (${m.name})`)

// 关键帧 1：原点、零 yaw；局部 mm → 世界 m
assert(near(m.positions[0], 1) && near(m.positions[1], 2) && near(m.positions[2], 3), 'kf1 point')

// 关键帧 2：yaw=90°，平移 (1,2,0)；点 (1,0,0) → (1,3,0)
assert(
  near(m.positions[3], 1) && near(m.positions[4], 3) && near(m.positions[5], 0),
  `kf2 point A (${m.positions[3]},${m.positions[4]},${m.positions[5]})`,
)
// 点 (0,1,0) → (0,2,0)
assert(
  near(m.positions[6], 0) && near(m.positions[7], 2) && near(m.positions[8], 0),
  `kf2 point B (${m.positions[6]},${m.positions[7]},${m.positions[8]})`,
)

// 缺字段必须报错，而不是静默返回空图
let bad = false
try {
  mapFile.parseXzmapText('{"map_name":"bad"}', 'bad.xzmap')
} catch {
  bad = true
}
assert(bad, 'missing keys throw')

// 文件入口：按扩展名 / JSON 文件头分流
const file = new File([json], 'unit.xzmap', { type: 'application/json' })
const fromFile = await mapFile.parseMapFile(file)
assert(fromFile.count === 3 && near(fromFile.positions[0], 1), 'parseMapFile .xzmap')

const sniff = new File([json], 'unit.map')
const fromSniff = await mapFile.parseMapFile(sniff)
assert(fromSniff.count === 3, 'parseMapFile JSON sniff')

if (!process.exitCode) console.log('\nall xzmap tests passed')
