// 点云图层 clear 后重新 setPoints 的回归测试 (src/three/layers.ts)
import { PointCloudLayer } from './layers.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

const layer = new PointCloudLayer({ size: 0.1 })

// 第一次渲染
const p1 = new Float32Array([0, 0, 0, 1, 2, 3])
layer.setPoints(p1, null)
assert(layer.geometry.getAttribute('position').count >= 2, 'first setPoints attaches position attribute')
assert(layer.geometry.drawRange.count === 2, 'first frame drawRange = 2')

// 关闭显示项时触发 clear，再重新订阅收到新帧
layer.clear()
assert(layer.geometry.drawRange.count === 0, 'clear hides points via drawRange')

const p2 = new Float32Array([10, 20, 30, 40, 50, 60, 70, 80, 90])
layer.setPoints(p2, null)
const attr = layer.geometry.getAttribute('position')
assert(attr === layer.geometry.getAttribute('position') && attr.count > 0, 'position attribute remains attached after clear')
assert(layer.geometry.drawRange.count === 3, 'new points drawRange = 3 after clear')
const arr = attr.array
assert(arr[0] === 10 && arr[1] === 20 && arr[2] === 30, 'new coordinates are written to attached buffer')
