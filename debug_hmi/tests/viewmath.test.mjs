// 顶视相机姿态回归测试 (src/three/viewMath.ts)
import { topViewPose } from './viewMath.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

const pose = topViewPose({ x: 10, y: -5, z: 1 }, 40)

assert(
  pose.up[0] === 0 && pose.up[1] === 0 && pose.up[2] === 1,
  'top view keeps Z-up (matches OrbitControls cached up axis)',
)
assert(
  pose.position[0] === 10 &&
    pose.position[1] < -5 &&
    pose.position[1] > -5.1 &&
    pose.position[2] > 1 + 40,
  'top view offsets slightly toward -Y and stays above target',
)
assert(
  pose.target[0] === 10 && pose.target[1] === -5 && pose.target[2] === 1,
  'top view targets the map/robot center',
)

// 用 lookAt 正交基验证画面方向：右 +X、上 +Y
{
  const [ex, ey, ez] = pose.position
  const [tx, ty, tz] = pose.target
  // 相机 z 轴 (eye-target) 归一化
  let zx = ex - tx
  let zy = ey - ty
  let zz = ez - tz
  const zl = Math.hypot(zx, zy, zz)
  zx /= zl
  zy /= zl
  zz /= zl
  // x = normalize(up × z), up=(0,0,1)
  let xx = pose.up[1] * zz - pose.up[2] * zy
  let xy = pose.up[2] * zx - pose.up[0] * zz
  let xz = pose.up[0] * zy - pose.up[1] * zx
  const xl = Math.hypot(xx, xy, xz)
  xx /= xl
  xy /= xl
  xz /= xl
  // y = z × x
  const yx = zy * xz - zz * xy
  const yy = zz * xx - zx * xz
  const yz = zx * xy - zy * xx
  assert(xx > 0.999 && Math.abs(xy) < 0.01 && xz < 0.01, 'screen right is +X')
  assert(Math.abs(yx) < 0.01 && yy > 0.999 && yz >= 0, 'screen up is +Y')
  assert(Math.abs(zx) < 0.01 && zy < 0 && zz > 0.999, 'camera looks down from +Z')
}
