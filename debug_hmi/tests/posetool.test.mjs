// 插件化工具：插件分类、地图点选提示与确认文案、上下移动单测。
import * as poseTool from './poseTool.mjs'

let ok = true
function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    ok = false
  } else {
    console.log('ok  :', msg)
  }
}

assert(typeof poseTool.isToolPluginKind === 'function', 'isToolPluginKind is exported')
assert(typeof poseTool.formatPoseToolConfirm === 'function', 'formatPoseToolConfirm is exported')
assert(typeof poseTool.poseToolBanner === 'function', 'poseToolBanner is exported')
assert(typeof poseTool.movePluginOrder === 'function', 'movePluginOrder is exported')
assert(Array.isArray(poseTool.TOOL_PLUGIN_ORDER), 'TOOL_PLUGIN_ORDER is exported')

if (typeof poseTool.isToolPluginKind === 'function') {
  for (const kind of ['common', 'service', 'drive', 'cache']) {
    assert(poseTool.isToolPluginKind(kind) === true, `tool kind recognized: ${kind}`)
  }
  for (const kind of ['initialpose', 'relocate', 'navgoal', 'control', 'maps']) {
    assert(poseTool.isToolPluginKind(kind) === false, `legacy fragmented kind removed: ${kind}`)
  }
  for (const kind of ['device', 'slam', 'nav', 'resources']) {
    assert(poseTool.isToolPluginKind(kind) === false, `data plugin kind is not tool: ${kind}`)
  }
}

if (Array.isArray(poseTool.TOOL_PLUGIN_ORDER)) {
  assert(poseTool.TOOL_PLUGIN_ORDER[0] === 'common', 'common functions is the first tool plugin')
  assert(
    poseTool.TOOL_PLUGIN_ORDER.indexOf('service') === 1 &&
      poseTool.TOOL_PLUGIN_ORDER.indexOf('drive') === 2 &&
      poseTool.TOOL_PLUGIN_ORDER.indexOf('cache') === 3,
    'common functions consolidate pose, map, control and task helpers; generic service/drive/cache remain',
  )
}

if (typeof poseTool.poseToolBanner === 'function') {
  assert(poseTool.poseToolBanner('initialpose').includes('初始位姿'), 'initial pose banner names the action')
  assert(poseTool.poseToolBanner('relocate').includes('重定位'), 'relocation banner names the action')
  assert(poseTool.poseToolBanner('navgoal').includes('导航目标点'), 'nav goal banner names the action')
}

if (typeof poseTool.formatPoseToolConfirm === 'function') {
  const pose = { x: 1.234, y: -2.345, theta: Math.PI / 2 }
  const initial = poseTool.formatPoseToolConfirm('initialpose', pose, '地图A')
  assert(initial.ok === true, 'initial pose confirmation is valid')
  assert(
    initial.ok &&
      initial.text.includes('/initialpose') &&
      initial.text.includes('x=1.23') &&
      initial.text.includes('y=-2.35') &&
      initial.text.includes('yaw=90.0°') &&
      initial.text.includes('地图A'),
    'initial pose confirmation includes topic, map, coordinates and yaw',
  )
  const nav = poseTool.formatPoseToolConfirm('navgoal', pose, '')
  assert(
    nav.ok === true && nav.text.includes('/move_base_simple/goal') && nav.text.includes('导航目标点'),
    'nav goal confirmation includes target topic and action name',
  )
  const reloc = poseTool.formatPoseToolConfirm('relocate', pose, '地图A')
  assert(
    reloc.ok === true && reloc.text.includes('/relocation') && reloc.text.includes('地图A'),
    'relocation confirmation includes service and map name',
  )
  const missing = poseTool.formatPoseToolConfirm('relocate', pose, '')
  assert(
    missing.ok === false && missing.reason.includes('map_name'),
    'relocation without map_name is rejected before sending',
  )
}

if (typeof poseTool.movePluginOrder === 'function') {
  const list = [
    { id: 'a', dock: 'left' },
    { id: 'b', dock: 'left' },
    { id: 'c', dock: 'canvas' },
    { id: 'd', dock: 'left' },
  ]
  assert(poseTool.movePluginOrder(list, 'b', -1) === true, 'move up succeeds')
  assert(list.map((p) => p.id).join(',') === 'b,a,c,d', 'b moves before a')
  assert(poseTool.movePluginOrder(list, 'a', 1) === true, 'move down skips canvas plugin')
  assert(list.map((p) => p.id).join(',') === 'b,c,d,a', 'a moves after next same-dock plugin')
  assert(poseTool.movePluginOrder(list, 'b', -1) === false, 'first plugin cannot move up')
  assert(poseTool.movePluginOrder(list, 'a', 1) === false, 'last same-dock plugin cannot move down')
  assert(poseTool.movePluginOrder(list, 'missing', 1) === false, 'unknown plugin is ignored')
}

if (!ok) process.exit(1)
console.log('\nall posetool tests passed')
