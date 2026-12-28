// NavDebugLayer 几何叠加层轻量单测（不需要 WebGL / 浏览器）。
import * as layers from './layers.mjs'

const { NavDebugLayer } = layers
const buildNavSweepLane = layers.buildNavSweepLane

let ok = true
function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    ok = false
  } else {
    console.log('ok  :', msg)
  }
}

const data = {
  pose: { valid: true, x: 1, y: 2, yaw: 0 },
  goal: { valid: true, x: 5, y: 2, yaw: 0 },
  path: [
    { x: 1, y: 2, yaw: 0 },
    { x: 3, y: 2, yaw: 0 },
    { x: 5, y: 2, yaw: 0 },
  ],
  footprint: [
    { x: -0.25, y: -0.22 },
    { x: 0.25, y: -0.22 },
    { x: 0.25, y: 0.22 },
    { x: -0.25, y: 0.22 },
  ],
  safety: {
    slowdownEnabled: true,
    hardStop: false,
    state: 'PASS',
    slowPolygon: [
      { x: 0.5, y: -0.5 },
      { x: 2.5, y: -0.5 },
      { x: 2.5, y: 0.5 },
      { x: 0.5, y: 0.5 },
    ],
    stopPolygon: [
      { x: 0.5, y: -0.3 },
      { x: 1.5, y: -0.3 },
      { x: 1.5, y: 0.3 },
      { x: 0.5, y: 0.3 },
    ],
  },
}

// 规划路径扫掠车道：按 path + footprint 连续插值生成左右边界，而不是每 2m 稀疏画轮廓
assert(typeof buildNavSweepLane === 'function', 'buildNavSweepLane is exported')
const lane = typeof buildNavSweepLane === 'function' ? buildNavSweepLane(data.path, data.footprint) : null
assert(!!lane, 'sweep lane is built from path + footprint')
assert(!!lane && lane.left.length >= 10, `lane samples are densified (${lane?.left.length ?? 0})`)
assert(
  !!lane && lane.left.length === lane.right.length && lane.left.length === lane.center.length,
  'left/right/center lane samples align',
)
assert(!!lane && Math.abs(lane.left[0].y - 2.22) < 1e-6, 'left boundary uses footprint left extent')
assert(!!lane && Math.abs(lane.right[0].y - 1.78) < 1e-6, 'right boundary uses footprint right extent')
const laneMid = lane ? lane.center[Math.floor(lane.center.length / 2)] : null
assert(
  !!laneMid && Math.abs(laneMid.x - 3) < 0.1 && Math.abs(laneMid.y - 2) < 1e-6,
  'centerline is continuously interpolated between path points',
)
const wrapPath = [
  { x: 0, y: 0, yaw: Math.PI - 0.1 },
  { x: 0.1, y: 0, yaw: -Math.PI + 0.1 },
]
const wrapLane = typeof buildNavSweepLane === 'function' ? buildNavSweepLane(wrapPath, data.footprint) : null
assert(
  !!wrapLane && wrapLane.left.every((p) => p.y < -0.2) && wrapLane.right.every((p) => p.y > 0.2),
  'yaw interpolation takes shortest angle across ±pi',
)
assert(
  typeof buildNavSweepLane === 'function' && buildNavSweepLane(data.path.slice(0, 1), data.footprint) === null,
  'single path point has no lane',
)
assert(
  typeof buildNavSweepLane === 'function' && buildNavSweepLane(data.path, []) === null,
  'missing footprint has no lane',
)

const layer = new NavDebugLayer()
layer.update(null, false)
assert(layer.object.visible === false, 'null hides layer')
layer.update(data, true)
assert(layer.object.visible === true, 'valid state shows layer')
assert(layer.object.children.length > 4, `creates overlay children (${layer.object.children.length})`)
const childByName = (name) => layer.object.children.find((c) => c.name === name)
const laneFill = childByName('nav-sweep-lane-fill')
assert(!!laneFill, 'draws swept lane fill mesh')
assert(
  !!laneFill && !!laneFill.material && laneFill.material.transparent && laneFill.material.opacity > 0 && laneFill.material.opacity < 1,
  'swept lane fill is semi-transparent',
)
const laneLeft = childByName('nav-sweep-left')
const laneRight = childByName('nav-sweep-right')
assert(!!laneLeft && !!laneRight, 'draws left and right swept lane boundaries')
assert(
  !!laneLeft && laneLeft.geometry.getAttribute('position').count > data.path.length,
  'lane boundaries contain continuous samples, not just sparse path points',
)
const plannedPath = childByName('nav-planned-path')
assert(!!plannedPath, 'planned center path is highlighted')
assert(
  !layer.object.children.some((c) => c.type === 'LineSegments'),
  'sparse every-2m footprint outlines are no longer drawn',
)

const actual = [
  { x: 1, y: 2 },
  { x: 1.5, y: 2.15 },
  { x: 2, y: 2.1 },
]
layer.update(data, true, actual)
const actualPath = childByName('nav-actual-path')
assert(!!actualPath, 'draws actual driven path')
assert(
  !!actualPath && !!plannedPath && actualPath.material.color.getHex() !== plannedPath.material.color.getHex(),
  'actual driven path uses a different color from planned path',
)
assert(
  !!actualPath && actualPath.geometry.getAttribute('position').count >= actual.length,
  'actual path geometry contains driven points',
)
layer.update(data, false)
assert(layer.object.visible === false, 'visible=false hides layer')
layer.update({ ...data, pose: { ...data.pose, valid: false } }, true)
assert(layer.object.visible === false, 'invalid pose hides layer')
layer.update(data, true)
layer.update(data, true)
assert(layer.object.visible === true, 'repeated updates dispose/recreate cleanly')

// slowdown disabled => no slow zone child; STOP zone still drawn
const stopOnly = {
  ...data,
  safety: { ...data.safety, slowdownEnabled: false },
}
layer.update(stopOnly, true)
assert(layer.object.visible === true, 'slowdown disabled still shows stop footprint/goal')

// 实际行驶轨迹缓冲：新任务清空、按距离采样、任务结束后保留上一段、超长截断
const NavActualPathBuffer = layers.NavActualPathBuffer
assert(typeof NavActualPathBuffer === 'function', 'NavActualPathBuffer is exported')
if (typeof NavActualPathBuffer === 'function') {
  const buf = new NavActualPathBuffer(0.05, 5)
  assert(buf.update(0, 0, false) === false, 'inactive buffer does not append')
  assert(buf.points().length === 0, 'inactive buffer stays empty')
  assert(buf.update(0, 0, true) === true, 'first active sample starts a new path')
  assert(buf.points().length === 1, 'first active point recorded')
  assert(buf.update(0.01, 0, true) === false, 'short movement does not add a point')
  assert(buf.update(0.1, 0, true) === true, 'movement above min step adds a point')
  assert(buf.points().length === 2, 'second point recorded')
  assert(buf.update(0.2, 0, false) === false, 'inactive tick after task keeps previous path')
  assert(buf.points().length === 2, 'finished task path remains visible')
  assert(buf.update(0.3, 0, true) === true, 'new task clears previous path')
  assert(buf.points().length === 1 && buf.points()[0].x === 0.3, 'new task starts at current pose')
  for (let i = 1; i <= 10; i++) buf.update(0.3 + i * 0.1, 0, true)
  assert(buf.points().length === 5 && buf.points()[4].x === 1.3, 'buffer is capped to latest points')
  buf.clear()
  assert(buf.points().length === 0, 'clear empties actual path')
}
process.exit(ok ? 0 : 1)
