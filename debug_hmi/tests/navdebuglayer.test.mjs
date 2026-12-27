// NavDebugLayer 几何叠加层轻量单测（不需要 WebGL / 浏览器）。
import { NavDebugLayer } from './layers.mjs'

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

const layer = new NavDebugLayer()
layer.update(null, false)
assert(layer.object.visible === false, 'null hides layer')
layer.update(data, true)
assert(layer.object.visible === true, 'valid state shows layer')
assert(layer.object.children.length > 4, `creates overlay children (${layer.object.children.length})`)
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
process.exit(ok ? 0 : 1)
