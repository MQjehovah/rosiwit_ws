export interface Vec3Like {
  x: number
  y: number
  z: number
}

export interface TopViewPose {
  up: [number, number, number]
  target: [number, number, number]
  position: [number, number, number]
}

/**
 * 顶视相机姿态（世界 Z 朝上）。
 *
 * OrbitControls 在构造时会缓存 camera.up 的旋转基准；顶视时不能把 up 改成 Y，
 * 否则后续旋转会绕错轴。这里保持 up=Z，并让相机相对目标略微向 -Y 偏移，
 * 避免视线与 up 完全共线导致 lookAt 奇异；屏幕上方为 +Y、右方为 +X。
 */
export function topViewPose(center: Vec3Like, spanInput: number): TopViewPose {
  const span = Math.max(20, Number.isFinite(spanInput) ? spanInput : 20)
  const tilt = Math.max(0.001, span * 0.001)
  return {
    up: [0, 0, 1],
    target: [center.x, center.y, center.z],
    position: [center.x, center.y - tilt, center.z + span * 1.1],
  }
}
