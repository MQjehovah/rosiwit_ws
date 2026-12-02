// 导航点下发 (2026-12-02, 与 RViz "2D Nav Goal" 等价): HMI 侧两段真实代码
//   1) DebugRosClient.publish('/move_base_simple/goal', PoseStamped) -> bridge.setNavGoal(x, y, yaw)
//   2) BridgeClient.setNavGoal -> ClientCommand{action: 9, x, y, yaw} 上 wire
// ws 边界用记录器替身, 其余全是真实代码 (protobuf 编解码、四元数转 yaw)。
import fs from 'node:fs'
import path from 'node:path'
import protobuf from 'protobufjs'
import { BridgeClient } from './bridge.mjs'
import { DebugRosClient } from './debugRos.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

// 从项目根目录跑 (scripts/test-ros.sh 的 cwd); 描述符不拷贝, 直接读仓库里的
const descriptor = JSON.parse(fs.readFileSync(path.resolve('src/ros/proto/debug_bridge.json'), 'utf8'))
const ClientCommand = protobuf.Root.fromJSON(descriptor).lookupType('debug_bridge.ClientCommand')

// ---------------------------------------------------------------- publish -> setNavGoal

{
  const client = new DebugRosClient('ws://127.0.0.1:1/')
  const sent = []
  client.bridge = {
    setNavGoal: (x, y, yaw) => {
      sent.push([x, y, yaw])
      return true
    },
  }
  const ok = client.publish('/move_base_simple/goal', {
    pose: { position: { x: 1.5, y: -2 }, orientation: { x: 0, y: 0, z: Math.sin(0.3), w: Math.cos(0.3) } },
  })
  assert(ok === true, 'publish(/move_base_simple/goal) returns bridge result')
  assert(sent.length === 1, 'nav goal forwarded to bridge.setNavGoal exactly once')
  const g = sent[0] || [NaN, NaN, NaN]
  assert(Math.abs(g[0] - 1.5) < 1e-9 && Math.abs(g[1] + 2) < 1e-9, `nav goal x/y forwarded (got ${g[0]}, ${g[1]})`)
  assert(Math.abs(g[2] - 0.6) < 1e-9, `nav goal yaw from quaternion (got ${g[2]}, want 0.6)`)
}

// ---------------------------------------------------------------- setNavGoal -> wire

{
  const bridge = new BridgeClient('ws://127.0.0.1:1/')
  assert(typeof bridge.setNavGoal === 'function', 'BridgeClient.setNavGoal exists')
  if (typeof bridge.setNavGoal === 'function') {
    const frames = []
    bridge.ws = { readyState: 1, send: (bytes) => frames.push(bytes) } // 1 = WebSocket.OPEN
    assert(bridge.setNavGoal(3, -1.5, 1.25) === true, 'setNavGoal returns true when socket open')
    assert(frames.length === 1, 'exactly one frame on the wire')
    const cmd = ClientCommand.decode(new Uint8Array(frames[0]))
    assert(cmd.action === 9, `action 9 = SET_NAV_GOAL (got ${cmd.action})`)
    assert(
      Math.abs(cmd.x - 3) < 1e-6 && Math.abs(cmd.y + 1.5) < 1e-6 && Math.abs(cmd.yaw - 1.25) < 1e-6,
      `x/y/yaw on the wire (got ${cmd.x}, ${cmd.y}, ${cmd.yaw})`,
    )
  }
}

if (!process.exitCode) console.log('\nall navgoal tests passed')
