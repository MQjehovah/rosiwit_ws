import fs from 'node:fs'
import zlib from 'node:zlib'
import protobuf from 'protobufjs'
import WebSocket from 'ws'

const url = process.env.BRIDGE_URL || 'ws://127.0.0.1:19100/'
const descriptor = JSON.parse(
  fs.readFileSync(new URL('../src/ros/proto/debug_bridge.json', import.meta.url), 'utf8'),
)
const root = protobuf.Root.fromJSON(descriptor)
const Envelope = root.lookupType('debug_bridge.Envelope')
const ClientCommand = root.lookupType('debug_bridge.ClientCommand')

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

const ws = new WebSocket(url, { perMessageDeflate: false })
ws.binaryType = 'arraybuffer'

const waiters = []
ws.on('message', (data) => {
  const msg = Envelope.decode(new Uint8Array(data))
  for (const w of [...waiters]) {
    if (w.match(msg)) {
      waiters.splice(waiters.indexOf(w), 1)
      w.resolve(msg)
    }
  }
})

const opened = new Promise((resolve, reject) => {
  ws.once('open', resolve)
  ws.once('error', reject)
})

function waitFor(match, timeout = 8000) {
  return new Promise((resolve, reject) => {
    const w = { match, resolve }
    waiters.push(w)
    setTimeout(() => {
      const i = waiters.indexOf(w)
      if (i >= 0) waiters.splice(i, 1)
      reject(new Error('timeout waiting for frame'))
    }, timeout)
  })
}

function send(cmd) {
  ws.send(ClientCommand.encode(ClientCommand.create(cmd)).finish())
}

function subscribe(stream, rate, voxel = 0, max = 0) {
  send({ action: 0, stream, rate_hz: rate, voxel, max_points: max })
}

await opened
console.log('connected', url)

const hello = await waitFor((m) => m.hello)
assert(hello.hello && hello.hello.name === 'debug_bridge', 'hello name')
console.log('      builtin streams:', hello.hello.streams.map((s) => s.name).join(','))

subscribe('tf', 10)
const tf = await waitFor((m) => m.tf)
assert(tf.tf && tf.tf.transforms.length > 0, 'tf transforms')
console.log('      tf', tf.tf.transforms.length, 'transforms, static=', tf.tf.is_static)

subscribe('status', 10)
const slam = await waitFor((m) => m.slam)
assert(slam.slam && slam.slam.map_name === 'demo', 'slam info')
console.log('      slam', slam.slam.map_name, slam.slam.matching_degree)

subscribe('logs', 5)
const log = await waitFor((m) => m.log, 15000)
assert(log.log && log.log.msg.length > 0, 'log entry')

// 通用话题：/curr_scan_point 点云
subscribe('/curr_scan_point', 4, 0.05, 0)
const cloud = await waitFor((m) => m.cloud && m.cloud.stream === '/curr_scan_point')
assert(cloud.cloud.count > 0, 'cloud count')
const raw = zlib.inflateSync(Buffer.from(cloud.cloud.xyz_cm))
assert(raw.length === cloud.cloud.count * 6, 'cloud xyz_cm length')
console.log(`      cloud count=${cloud.cloud.count} bytes=${cloud.cloud.xyz_cm.length}`)

// 通用话题：/scan 激光
subscribe('/scan', 10)
const laser = await waitFor((m) => m.laser)
assert(laser.laser && laser.laser.stream === '/scan', 'laser stream = /scan')
assert(laser.laser.ranges.byteLength > 0, 'laser ranges')
const laserBytes = Uint8Array.from(laser.laser.ranges)
const ranges = new Float32Array(laserBytes.buffer)
assert(ranges.length > 100, 'laser range count')
assert(laser.laser.intensities.byteLength === laser.laser.ranges.byteLength, 'laser intensities length')
const intensityBytes = Uint8Array.from(laser.laser.intensities)
const intensities = new Float32Array(intensityBytes.buffer)
assert(intensities.length === ranges.length, 'laser intensity count')
assert(intensities.some((v) => v > 0), 'laser intensities non-zero')

// 通用话题：Path / Polygon
subscribe('/global_path', 2)
const path = await waitFor((m) => m.path)
assert(path.path && path.path.stream === '/global_path' && path.path.poses.length > 0, 'path poses')

subscribe('/robot_footprint', 1)
const poly = await waitFor((m) => m.polygon)
assert(poly.polygon && poly.polygon.stream === '/robot_footprint', 'polygon stream')
assert(poly.polygon.xy.byteLength >= 24, 'polygon xy')

// 单帧请求：/map 栅格
const gridPromise = waitFor((m) => m.grid, 30000)
send({ action: 2, stream: '/map', refresh: true })
const g = await gridPromise
assert(g.grid.stream === '/map' && g.grid.width > 0 && g.grid.height > 0, 'grid dims + stream')
const cells = zlib.inflateSync(Buffer.from(g.grid.data))
assert(cells.length === g.grid.width * g.grid.height, 'grid cells')
console.log(`      grid ${g.grid.width}x${g.grid.height} res=${g.grid.resolution}`)

// 单帧请求：/global_map 大点云
const gmPromise = waitFor((m) => m.cloud && m.cloud.stream === '/global_map', 30000)
send({ action: 2, stream: '/global_map', voxel: 0.05, max_points: 0 })
const gm = await gmPromise
assert(gm.cloud.count > 0, 'global_map count')

// 速率 / 总流量统计
const stat = await waitFor((m) => m.stat && m.stat.topic, 10000)
assert(stat.stat.rate_hz >= 0 && stat.stat.total_bytes >= 0, 'stat rate/total')

// 地图列表 / 每话题缓存开关
send({ action: 10 })
const mapsMsg = await waitFor((m) => m.maps)
assert(mapsMsg.maps && mapsMsg.maps.maps.length > 0, 'get_maps returns map list')
assert(mapsMsg.maps.maps[0].uuid && mapsMsg.maps.maps[0].map_yaml, 'map metadata present')
send({ action: 11, stream: '/scan', keep_cache: true })
const cacheOn = await waitFor((m) => m.status && m.status.stream === '/scan' && /cache/.test(m.status.message || ''))
assert(cacheOn.status.ok === true, 'set_cache on ack')
send({ action: 11, stream: '/scan', keep_cache: false })

send({ action: 3, x: 1, y: 2, yaw: 0.5 })
await waitFor((m) => m.status && m.status.stream === 'initialpose')

// 导航点 (2026-12-02): 与 RViz "2D Nav Goal" 等价 -> 桥在设备上发 /move_base_simple/goal。
// ack 必须回显解出来的 x/y/yaw —— 证明复用的 7/8/9 字段没接错。
send({ action: 9, x: 3, y: -1.5, yaw: 1.25 })
const navAck = await waitFor((m) => m.status && m.status.stream === '/move_base_simple/goal')
assert(navAck.status.ok === true, 'nav goal acked')
assert(
  /x=3\.00 y=-1\.50 yaw=1\.25/.test(navAck.status.message || ''),
  `nav goal echoes x/y/yaw (got "${navAck.status.message}")`,
)

send({ action: 5 })
const topics = await waitFor((m) => m.topics)
assert(topics.topics.topics.length > 0, 'topic list')
console.log('      topics', topics.topics.topics.length)

ws.close()
if (!process.exitCode) console.log('\nall bridge tests passed')
