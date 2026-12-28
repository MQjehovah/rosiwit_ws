// 调试 HMI 工具插件：插件分类、地图点选提示 / 确认文案、插件顺序调整（纯函数，可单测）。

export const TOOL_PLUGIN_ORDER = [
  'service',
  'drive',
  'initialpose',
  'relocate',
  'navgoal',
  'control',
  'maps',
  'cache',
] as const

export type ToolPluginKind = (typeof TOOL_PLUGIN_ORDER)[number]
export type PoseTool = 'initialpose' | 'relocate' | 'navgoal'

const TOOL_PLUGIN_SET = new Set<string>(TOOL_PLUGIN_ORDER)

export function isToolPluginKind(kind: string): kind is ToolPluginKind {
  return TOOL_PLUGIN_SET.has(kind)
}

export function poseToolBanner(tool: PoseTool): string {
  const label =
    tool === 'initialpose'
      ? '初始位姿（/initialpose）'
      : tool === 'relocate'
        ? '重定位（/relocation）'
        : '导航目标点'
  return `在地图上点击标注${label}，拖动调整朝向，松开后确认下发（Esc 取消）`
}

export interface PoseForConfirm {
  x: number
  y: number
  theta: number
}

export type PoseToolConfirmResult =
  | { ok: true; text: string }
  | { ok: false; reason: string }

export function formatPoseToolConfirm(
  tool: PoseTool,
  pose: PoseForConfirm,
  mapName: string,
): PoseToolConfirmResult {
  const x = pose.x.toFixed(2)
  const y = pose.y.toFixed(2)
  const yaw = ((pose.theta * 180) / Math.PI).toFixed(1)
  const map = mapName || '（当前无地图）'
  if (tool === 'relocate') {
    if (!mapName) {
      return { ok: false, reason: '没有地图名 map_name，无法调用 /relocation 服务' }
    }
    return {
      ok: true,
      text: `调用 /relocation 服务？\n地图：${mapName}\nx=${x} y=${y} yaw=${yaw}°`,
    }
  }
  if (tool === 'initialpose') {
    return {
      ok: true,
      text: `发布 /initialpose 初始位姿？\n地图：${map}\nx=${x} y=${y} yaw=${yaw}°`,
    }
  }
  return {
    ok: true,
    text: `下发导航目标点？\n话题：/move_base_simple/goal\n地图：${map}\nx=${x} y=${y} yaw=${yaw}°`,
  }
}

export interface OrderablePlugin {
  id: string
  dock: string
}

/**
 * 在同 dock 组内上移/下移一个插件（delta = -1 / +1）。原地修改数组，返回是否有变化。
 * 只和相同 dock 的相邻插件交换，避免隐藏在画布的插件阻断左侧列表移动。
 */
export function movePluginOrder<T extends OrderablePlugin>(plugins: T[], id: string, delta: number): boolean {
  if (!delta) return false
  const idx = plugins.findIndex((p) => p.id === id)
  if (idx < 0) return false
  const dock = plugins[idx].dock
  const step = delta > 0 ? 1 : -1
  let target = idx + step
  while (target >= 0 && target < plugins.length && plugins[target].dock !== dock) {
    target += step
  }
  if (target < 0 || target >= plugins.length) return false
  const [item] = plugins.splice(idx, 1)
  plugins.splice(target, 0, item)
  return true
}
