// 断开再连接回归：客户端手动 disconnect 后，再次连上应恢复已有订阅（TF / 显示项 / 原始话题）。
import fs from 'node:fs'
import path from 'node:path'
import protobuf from 'protobufjs'
import { BridgeClient } from './bridge.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

const descriptor = JSON.parse(fs.readFileSync(path.resolve('src/ros/proto/debug_bridge.json'), 'utf8'))
const root = protobuf.Root.fromJSON(descriptor)
const Envelope = root.lookupType('debug_bridge.Envelope')
const ClientCommand = root.lookupType('debug_bridge.ClientCommand')

function helloFrame() {
  const bytes = Envelope.encode(
    Envelope.create({ hello: { name: 'debug_bridge', version: '9', streams: [] } }),
  ).finish()
  return bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength)
}

const instances = []
class FakeWebSocket {
  static OPEN = 1
  static CLOSED = 3
  readyState = 0
  sent = []
  onopen = null
  onerror = null
  onclose = null
  onmessage = null

  constructor(url) {
    this.url = url
    instances.push(this)
  }
  send(bytes) {
    this.sent.push(Uint8Array.from(bytes))
  }
  close() {
    this.closedByClient = true
    this.readyState = 3
    if (this.onclose) this.onclose({ code: 1000, reason: '' })
  }
  openAndHello() {
    this.readyState = 1
    if (this.onopen) this.onopen({})
    if (this.onmessage) this.onmessage({ data: helloFrame() })
  }
}

globalThis.WebSocket = FakeWebSocket

const decodeCommands = (ws) => ws.sent.map((b) => ClientCommand.decode(b))

async function connectAndHello(bridge) {
  const p = bridge.connect()
  const ws = instances[instances.length - 1]
  ws.openAndHello()
  await p
  await new Promise((r) => setTimeout(r, 0))
  return ws
}

{
  const bridge = new BridgeClient('ws://test/')
  bridge.autoReconnect = false
  bridge.setSubscription('tf', { rate: 10 })

  const ws1 = await connectAndHello(bridge)
  const first = decodeCommands(ws1)
  assert(first.some((c) => c.action === 0 && c.stream === 'tf'), 'initial SUBSCRIBE sent for tf')
  assert(bridge.rawSubscribe('/foo', 3) === true, 'rawSubscribe sends while connected')
  const afterRaw = decodeCommands(ws1)
  assert(
    afterRaw.some((c) => c.action === 6 && c.topic === '/foo'),
    'initial RAW_SUBSCRIBE sent for /foo',
  )

  bridge.disconnect()
  assert(bridge.connected === false, 'disconnect closes logical connection')

  const ws2 = await connectAndHello(bridge)
  const again = decodeCommands(ws2)
  assert(again.some((c) => c.action === 0 && c.stream === 'tf'), 'SUBSCRIBE restored after reconnect')
  assert(again.some((c) => c.action === 6 && c.topic === '/foo'), 'RAW_SUBSCRIBE restored after reconnect')
  bridge.disconnect()
}

{
  // 半开连接：已连接但长时间收不到任何帧时，客户端应主动关闭以触发重连。
  const bridge = new BridgeClient('ws://test/')
  bridge.autoReconnect = false
  bridge.staleTimeoutMs = 30
  const ws = await connectAndHello(bridge)
  assert(ws.closedByClient !== true, 'connection still open right after hello')
  await new Promise((r) => setTimeout(r, 80))
  assert(ws.closedByClient === true, 'stale connection closed by client watchdog')
  assert(/超时|断开/.test(bridge.lastError), 'stale close records an error reason')
  bridge.disconnect()
}

{
  // 新命令：SET_CACHE / GET_MAPS
  const bridge = new BridgeClient('ws://test/')
  bridge.autoReconnect = false
  const ws = await connectAndHello(bridge)
  assert(bridge.setTopicCache('/scan', true) === true, 'setTopicCache sends')
  const cmds = decodeCommands(ws)
  const cacheCmd = cmds.find((c) => c.action === 11)
  assert(cacheCmd && cacheCmd.stream === '/scan' && cacheCmd.keep_cache === true, 'SET_CACHE payload')

  const p = bridge.getMaps()
  const mapsFrame = Envelope.encode(
    Envelope.create({
      maps: {
        current_map: 'demo',
        maps: [
          { id: 1, name: 'demo', uuid: 'u1', origin_x: -1, origin_y: 2, resolution: 0.05, map_yaml: '/maps/u1/map.yaml', current: true },
        ],
      },
    }),
  ).finish()
  const data = mapsFrame.buffer.slice(mapsFrame.byteOffset, mapsFrame.byteOffset + mapsFrame.byteLength)
  ws.readyState = 1
  if (ws.onmessage) ws.onmessage({ data })
  const list = await p
  assert(list.current_map === 'demo' && list.maps.length === 1, 'GET_MAPS response parsed')
  assert(list.maps[0].origin_x === -1 && list.maps[0].current === true, 'map metadata parsed')
  bridge.disconnect()
}

if (!process.exitCode) console.log('\nall reconnect tests passed')
