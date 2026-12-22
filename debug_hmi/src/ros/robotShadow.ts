/**
 * /device/robot_shadow 合并逻辑。
 *
 * 设备偶发只带部分字段或把模式字段短暂发成空串；直接整体替换会让界面上的
 * robot_state 等字段一会儿有一会儿没有。这里做浅合并，并对关键文本字段
 * 的空串做保持，property 嵌套对象也按字段合并。
 */

export type ShadowRecord = Record<string, any>

const HOLD_IF_EMPTY = new Set([
  'robot_state',
  'control_mode',
  'clean_mode',
  'map_name',
  'device_id',
  'product_id',
  'product_sub_model',
  'state_4G',
  'wifi_state',
  'crash_state',
  'fall_state',
])

function isPlainObject(value: unknown): value is ShadowRecord {
  return !!value && typeof value === 'object' && !Array.isArray(value)
}

export function mergeRobotShadow(
  prev: ShadowRecord | null | undefined,
  incoming: unknown,
): ShadowRecord {
  const base: ShadowRecord = isPlainObject(prev) ? prev : {}
  if (!isPlainObject(incoming)) return base
  const out: ShadowRecord = { ...base }

  for (const [key, value] of Object.entries(incoming)) {
    if (value === undefined) continue

    if (key === 'property' && isPlainObject(value)) {
      const prevProp = isPlainObject(base.property) ? base.property : {}
      out.property = { ...prevProp, ...value }
      continue
    }

    if (
      HOLD_IF_EMPTY.has(key) &&
      typeof value === 'string' &&
      value === '' &&
      typeof base[key] === 'string' &&
      base[key] !== ''
    ) {
      continue
    }

    out[key] = value
  }
  return out
}

/** 机器状态枚举 -> 中文；保留原始值作为 title 供排查 */
export const ROBOT_STATE_LABELS: Record<string, string> = {
  ROBOT_MODE_IDLE: '空闲',
  ROBOT_MODE_TASK: '任务中',
  ROBOT_MODE_CLEAN: '清洁中',
  ROBOT_MODE_CLEANING: '清洁中',
  ROBOT_MODE_MAPPING: '建图中',
  ROBOT_MODE_CHARGING: '充电中',
  ROBOT_MODE_PAUSE: '暂停',
  ROBOT_MODE_ERROR: '故障',
  ROBOT_MODE_MANUAL: '手动',
  ROBOT_MODE_RETURN: '回桩中',
}

export function robotStateLabel(value: unknown): string {
  const raw = String(value ?? '')
  if (!raw) return '—'
  return ROBOT_STATE_LABELS[raw] || raw
}
