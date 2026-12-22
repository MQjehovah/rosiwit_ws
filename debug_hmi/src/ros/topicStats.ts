/**
 * 右侧话题列表的稳定频率 / TTL 计算。
 *
 * bridge 约 2Hz 上报一次累计帧数，前端也按 500ms 采样；直接拿相邻两次计数差
 * 算 Hz 会因相位错开出现 0Hz / 高Hz 交替。这里用最长 4s 的滑动窗口估算频率，
 * 短时间内没有新帧时保持上次频率，超过 hold 时间才归零。
 */

export interface RateSample {
  t: number
  count: number
}

interface TrackerState {
  samples: RateSample[]
  lastHz: number
  lastCount: number
  lastChangeAt: number
}

export class TopicRateTracker {
  private states = new Map<string, TrackerState>()

  constructor(
    private readonly windowMs = 4000,
    private readonly holdMs = 3000,
  ) {}

  update(topic: string, now: number, count: number, fallbackHz = 0): number {
    let st = this.states.get(topic)
    const safeCount = Number.isFinite(count) && count > 0 ? count : 0
    const safeFallback =
      Number.isFinite(fallbackHz) && fallbackHz > 0 ? fallbackHz : 0

    if (!st || safeCount < st.lastCount) {
      st = {
        samples: [{ t: now, count: safeCount }],
        lastHz: safeFallback,
        lastCount: safeCount,
        lastChangeAt: now,
      }
      this.states.set(topic, st)
      return st.lastHz
    }

    const last = st.samples[st.samples.length - 1]
    if (last && last.t === now) {
      last.count = safeCount
    } else {
      st.samples.push({ t: now, count: safeCount })
    }

    const increased = safeCount > st.lastCount
    if (increased) {
      st.lastCount = safeCount
      st.lastChangeAt = now
    }

    // 只保留窗口内的样本；至少保留一个基线样本
    while (st.samples.length > 1 && now - st.samples[0].t > this.windowMs) {
      st.samples.shift()
    }

    if (increased) {
      const base = st.samples[0]
      const span = now - base.t
      if (span >= 400) {
        const hz = (safeCount - base.count) / (span / 1000)
        if (hz > 0) st.lastHz = hz
        else if (st.lastHz <= 0 && safeFallback > 0) st.lastHz = safeFallback
      } else if (st.lastHz <= 0 && safeFallback > 0) {
        st.lastHz = safeFallback
      }
    } else if (now - st.lastChangeAt > this.holdMs) {
      // 超过超时窗口没有新帧：频率归零，重建基线，避免恢复时用旧样本算出尖峰
      st.lastHz = 0
      st.samples = [{ t: now, count: safeCount }]
    } else if (st.lastHz <= 0 && safeFallback > 0) {
      st.lastHz = safeFallback
    }

    return st.lastHz
  }

  reset(): void {
    this.states.clear()
  }
}

/** TTL：约 3 个消息周期，限制在 2~10s；无频率时默认 3s */
export function computeTopicTtl(hz: number): number {
  if (!Number.isFinite(hz) || hz <= 0) return 3000
  const period = 1000 / hz
  const ttl = Math.max(2000, Math.min(10000, period * 3))
  return Math.round(ttl / 100) * 100
}

export function isTopicActive(ageMs: number, ttlMs: number): boolean {
  return Number.isFinite(ageMs) && ageMs >= 0 && ageMs <= ttlMs
}
