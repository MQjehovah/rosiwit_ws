<template>
  <div class="rm">
    <div class="badges">
      <span class="badge" :class="state.status === 'open' ? 'ok' : 'bad'">
        {{ state.status === 'open' ? 'bridge 在线' : 'bridge 离线' }}
      </span>
      <span class="badge ghost">FPS {{ state.fps.toFixed(0) }}</span>
      <span class="badge ghost">{{ cores }} 核</span>
    </div>

    <div class="rm-section">
      <div class="rm-title">网络（桥接下发）</div>
      <div class="rm-big">
        <b>{{ rateText(state.totalRate) }}</b>
        <span>累计 {{ bytesText(state.totalBytes) }}</span>
      </div>
      <div class="rm-sub">
        <span>丢帧 {{ droppedTotal }}</span>
        <span>显示项 {{ state.displays.filter((d) => d.enabled).length }}</span>
      </div>
      <div v-if="topTopics.length" class="rm-list">
        <div class="rm-list-head">
          <span>话题</span>
          <span>速率</span>
        </div>
        <div v-for="t in topTopics" :key="t[0]" class="rm-row">
          <span class="rm-name" :title="t[0]">{{ t[0] }}</span>
          <span class="mono">{{ rateText(t[1].rate) }}</span>
        </div>
      </div>
    </div>

    <div class="rm-section">
      <div class="rm-title">CPU / 内存</div>
      <div class="rm-grid">
        <div>
          <span class="rm-label">Electron 进程 CPU</span>
          <b :class="cpuClass(sys.cpuPercent)">{{ sys.cpuPercent == null ? '—' : sys.cpuPercent.toFixed(1) + '%' }}</b>
        </div>
        <div>
          <span class="rm-label">Electron 工作集</span>
          <b>{{ sys.memoryMB == null ? '—' : sys.memoryMB.toFixed(0) + ' MB' }}</b>
        </div>
        <div>
          <span class="rm-label">JS 堆已用</span>
          <b>{{ heap.used == null ? '—' : heap.used.toFixed(1) + ' MB' }}</b>
        </div>
        <div>
          <span class="rm-label">JS 堆上限</span>
          <b>{{ heap.limit == null ? '—' : heap.limit.toFixed(0) + ' MB' }}</b>
        </div>
      </div>
      <div v-if="heapPct != null" class="bar">
        <i :class="{ warn: heapPct > 70 }" :style="{ width: Math.min(100, heapPct) + '%' }" />
      </div>
      <div class="rm-sub">
        <span v-if="sys.processCount != null">进程 {{ sys.processCount }} 个</span>
        <span v-else>{{ isDesktop ? '读取系统指标中…' : '浏览器环境不暴露 Electron/CPU 指标' }}</span>
        <span v-if="sys.error" class="bad">{{ sys.error }}</span>
      </div>
    </div>

    <div class="rm-section">
      <div class="rm-title">GPU / 渲染</div>
      <div class="rm-grid">
        <div>
          <span class="rm-label">绘制调用</span>
          <b>{{ state.rendererStats.calls }}</b>
        </div>
        <div>
          <span class="rm-label">当前点数</span>
          <b>{{ compact(state.rendererStats.points) }}</b>
        </div>
        <div>
          <span class="rm-label">三角形</span>
          <b>{{ compact(state.rendererStats.triangles) }}</b>
        </div>
        <div>
          <span class="rm-label">几何 / 纹理</span>
          <b>{{ state.rendererStats.geometries }} / {{ state.rendererStats.textures }}</b>
        </div>
      </div>
      <div class="rm-sub">
        <span>DPR {{ dpr.toFixed(1) }}</span>
        <span>GPU 显存占用浏览器不暴露</span>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import { state } from '../../ros/app'

const isDesktop = typeof window !== 'undefined' && !!window.hmiDesktop?.isDesktop
const cores = typeof navigator !== 'undefined' ? navigator.hardwareConcurrency || 0 : 0
const dpr = typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1
const sys = reactive({
  cpuPercent: null as number | null,
  memoryMB: null as number | null,
  processCount: null as number | null,
  error: '',
})
const heap = reactive({
  used: null as number | null,
  limit: null as number | null,
})

let timer: number | null = null
let disposed = false

async function poll(): Promise<void> {
  const mem = (performance as any).memory
  if (mem) {
    heap.used = Number(mem.usedJSHeapSize) / 1024 / 1024
    heap.limit = Number(mem.jsHeapSizeLimit) / 1024 / 1024
  }
  const api = window.hmiDesktop?.getSystemStats
  if (!api) return
  try {
    const res = await api()
    if (disposed) return
    if (res && res.ok) {
      sys.cpuPercent = res.cpuPercent ?? null
      sys.memoryMB = res.memoryMB ?? null
      sys.processCount = res.processCount ?? null
      sys.error = ''
    } else {
      sys.error = res?.error || '读取失败'
    }
  } catch (e) {
    sys.error = (e as Error).message
  }
}

onMounted(() => {
  void poll()
  timer = window.setInterval(() => void poll(), 1000)
})
onBeforeUnmount(() => {
  disposed = true
  if (timer !== null) clearInterval(timer)
})

const droppedTotal = computed(() =>
  Object.values(state.stats).reduce((n, s) => n + (s.dropped || 0), 0),
)

// 保持话题首次出现的顺序，不按瞬时速率重排或隐藏 0 速率的已见话题，避免列表跳动
const topTopics = computed(() =>
  Object.entries(state.topicTraffic).filter(([, v]) => v.total > 0 || v.rate > 0),
)

const heapPct = computed(() => {
  if (heap.used == null || !heap.limit) return null
  return (heap.used / heap.limit) * 100
})

function cpuClass(v: number | null): string {
  if (v == null) return ''
  if (v > 85) return 'bad'
  if (v > 60) return 'warn'
  return 'ok'
}

function rateText(bytesPerSec: number): string {
  return `${bytesText(bytesPerSec)}/s`
}

function bytesText(n: number): string {
  if (!Number.isFinite(n) || n <= 0) return '0 B'
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(2)} MB`
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`
  return `${Math.round(n)} B`
}

function compact(n: number): string {
  if (!Number.isFinite(n)) return '—'
  if (n >= 1e6) return `${(n / 1e6).toFixed(2)}M`
  if (n >= 1e3) return `${(n / 1e3).toFixed(1)}k`
  return String(Math.round(n))
}
</script>

<style scoped>
.rm {
  padding: 8px 9px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  font-size: 10.5px;
  color: var(--text);
}
.badges {
  display: flex;
  gap: 5px;
  flex-wrap: wrap;
}
.badge {
  font-size: 10px;
  padding: 2px 7px;
  border-radius: 4px;
  border: 1px solid var(--line);
  background: #0e1620;
}
.badge.ok {
  color: #6ee7b7;
  border-color: rgba(52, 211, 153, 0.45);
  background: rgba(52, 211, 153, 0.1);
}
.badge.bad {
  color: #fca5a5;
  border-color: rgba(248, 113, 113, 0.5);
  background: rgba(248, 113, 113, 0.12);
}
.badge.ghost {
  color: var(--dim);
}
.rm-section {
  padding-top: 6px;
  border-top: 1px dashed rgba(30, 42, 56, 0.8);
}
.rm-title {
  font-size: 9.5px;
  color: var(--dim);
  margin-bottom: 4px;
}
.rm-big {
  display: flex;
  align-items: baseline;
  gap: 8px;
}
.rm-big b {
  font-size: 15px;
  color: #7dd3fc;
  font-variant-numeric: tabular-nums;
}
.rm-big span {
  color: #7f97ab;
  font-size: 10px;
}
.rm-sub {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
  margin-top: 4px;
  color: #6f8396;
  font-size: 9.5px;
}
.rm-list {
  margin-top: 5px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.rm-list-head {
  display: flex;
  justify-content: space-between;
  gap: 8px;
  color: #54687a;
  font-size: 9px;
}
.rm-row {
  display: flex;
  justify-content: space-between;
  gap: 8px;
  color: #93a8bc;
}
.rm-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.mono {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-variant-numeric: tabular-nums;
}
.rm-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px 10px;
}
.rm-grid > div {
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.rm-label {
  font-size: 9.5px;
  color: var(--dim);
}
.rm-grid b {
  color: #cfe4f5;
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
}
.ok-text,
.rm-grid b.ok {
  color: #6ee7b7;
}
.rm-grid b.warn {
  color: #fcd34d;
}
.rm-grid b.bad,
.bad {
  color: #fca5a5;
}
.bar {
  height: 4px;
  border-radius: 2px;
  background: #12202c;
  overflow: hidden;
  margin-top: 6px;
}
.bar i {
  display: block;
  height: 100%;
  background: #38bdf8;
}
.bar i.warn {
  background: #fbbf24;
}
</style>
