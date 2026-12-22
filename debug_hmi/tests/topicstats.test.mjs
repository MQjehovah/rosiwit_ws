// 右侧话题频率/TTL 稳定性测试 (src/ros/topicStats.ts)
import { TopicRateTracker, computeTopicTtl, isTopicActive } from './topicStats.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

function near(a, b, eps = 1e-6) {
  return a === b || Math.abs(a - b) <= eps
}

// 10Hz：bridge 每 500ms 上报一次累计帧数
{
  const tracker = new TopicRateTracker()
  const rates = []
  for (let i = 0; i <= 16; i++) {
    rates.push(tracker.update('/scan', 10000 + i * 500, i * 5, 0))
  }
  // 首次没有历史用 fallback=0；之后应稳定在 10Hz，不出现 0/10 交替
  assert(rates[0] === 0, 'first sample has no rate yet')
  assert(rates.slice(2).every((r) => near(r, 10, 0.01)), '10Hz rate is stable without flicker')
}

// 1Hz 慢话题：累计帧数每 1s 才增加 1，中间 500ms 采样不变
{
  const tracker = new TopicRateTracker()
  const rates = []
  for (let i = 0; i <= 20; i++) {
    const count = Math.floor(i / 2)
    rates.push(tracker.update('/slow', 20000 + i * 500, count, 0))
  }
  const afterWarmup = rates.slice(4)
  assert(afterWarmup.every((r) => near(r, 1, 0.05)), `1Hz slow topic stays near 1Hz (${afterWarmup[0]})`)
}

// 归零：超过 hold 时间没有新消息后频率应归零
{
  const tracker = new TopicRateTracker(4000, 3000)
  tracker.update('/stop', 0, 0)
  for (let i = 1; i <= 4; i++) tracker.update('/stop', i * 500, i * 5)
  assert(near(tracker.update('/stop', 2500, 20), 10), 'rate before stopping')
  const after = tracker.update('/stop', 7000, 20)
  assert(after === 0, 'rate decays to 0 after hold window')
}

// 计数重置（断线重连）不产生负频率
{
  const tracker = new TopicRateTracker()
  tracker.update('/x', 0, 100)
  tracker.update('/x', 500, 105)
  const reset = tracker.update('/x', 1000, 1)
  assert(Number.isFinite(reset) && reset >= 0, 'counter reset keeps non-negative rate')
}

// TTL 与活跃判定
{
  assert(computeTopicTtl(10) === 2000, '10Hz TTL clamps to 2s')
  assert(computeTopicTtl(1) === 3000, '1Hz TTL is 3s')
  assert(computeTopicTtl(0.5) === 6000, '0.5Hz TTL is 6s')
  assert(computeTopicTtl(0) === 3000, 'unknown rate TTL defaults to 3s')
  assert(isTopicActive(500, 3000) === true, 'fresh message is active')
  assert(isTopicActive(3001, 3000) === false, 'expired message is inactive')
  assert(isTopicActive(-1, 3000) === false, 'missing age is inactive')
}
