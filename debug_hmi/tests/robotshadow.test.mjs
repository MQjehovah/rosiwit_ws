// /device/robot_shadow 合并与状态映射测试 (src/ros/robotShadow.ts)
import { mergeRobotShadow, robotStateLabel } from './robotShadow.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

// 部分字段消息不清掉已有 robot_state
{
  const a = mergeRobotShadow(null, {
    online: true,
    robot_state: 'ROBOT_MODE_TASK',
    map_name: 'A',
    property: { bms_soc: 80, Temp: 25 },
  })
  const b = mergeRobotShadow(a, { property: { bms_soc: 79 } })
  assert(b.robot_state === 'ROBOT_MODE_TASK', 'partial update keeps robot_state')
  assert(b.map_name === 'A' && b.online === true, 'partial update keeps top-level fields')
  assert(b.property.bms_soc === 79 && b.property.Temp === 25, 'property object merges fields')
}

// 模式字段短暂为空串时保持上一个有效值
{
  const a = { robot_state: 'ROBOT_MODE_TASK', online: true }
  const b = mergeRobotShadow(a, { robot_state: '', control_mode: '' })
  assert(b.robot_state === 'ROBOT_MODE_TASK', 'empty robot_state does not clear previous mode')
  assert(b.control_mode === '', 'first empty control_mode stays empty until a value arrives')
  const c = mergeRobotShadow({ control_mode: 'CONTROL_MODE_AUTO' }, { control_mode: '' })
  assert(c.control_mode === 'CONTROL_MODE_AUTO', 'empty control_mode keeps previous value')
}

// 数组字段按新消息整体替换
{
  const a = { fault: [{ code: '1' }] }
  const b = mergeRobotShadow(a, { fault: [] })
  assert(Array.isArray(b.fault) && b.fault.length === 0, 'fault array is replaced')
}

// 状态中文映射
{
  assert(robotStateLabel('ROBOT_MODE_TASK') === '任务中', 'ROBOT_MODE_TASK label')
  assert(robotStateLabel('ROBOT_MODE_IDLE') === '空闲', 'ROBOT_MODE_IDLE label')
  assert(robotStateLabel('ROBOT_MODE_CUSTOM') === 'ROBOT_MODE_CUSTOM', 'unknown value kept raw')
  assert(robotStateLabel('') === '—', 'empty value shows dash')
}
