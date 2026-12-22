<template>
  <div class="cs">
    <div class="cs-map">
      <div class="cs-map-head">
        <span>当前地图</span>
        <b :title="mapName">{{ mapName || '—' }}</b>
      </div>
      <div class="cs-grid">
        <div>
          <span>地图 ID</span>
          <b class="mono">{{ currentMap ? currentMap.id : '—' }}</b>
        </div>
        <div>
          <span>UUID</span>
          <b class="mono" :title="currentMap?.uuid">{{ currentMap?.uuid || '—' }}</b>
        </div>
        <div>
          <span>模式</span>
          <b>{{ modeText }}</b>
        </div>
        <div>
          <span>定位状态</span>
          <b :class="statusClass">{{ statusText }}</b>
        </div>
        <div>
          <span>匹配度</span>
          <b>{{ pct(state.slamState?.localization?.match.fitness) }}</b>
        </div>
      </div>
      <div v-if="currentMap" class="cs-origin">
        origin {{ currentMap.origin_x.toFixed(2) }}, {{ currentMap.origin_y.toFixed(2) }} · res
        {{ currentMap.resolution.toFixed(2) }}
      </div>
      <div v-else class="cs-origin">地图列表尚未返回，暂无地图 ID（确认 bridge 已更新并支持地图列表）</div>
    </div>

    <div class="cs-spark">
      <div class="cs-spark-head">
        <span>fitness 曲线（最近 {{ state.slamFitnessHistory.length }}s）</span>
        <span>当前 {{ pct(state.slamState?.localization?.match.fitness) }}</span>
      </div>
      <svg
        v-if="sparkSegments.length"
        class="cs-spark-svg"
        viewBox="0 0 120 24"
        preserveAspectRatio="none"
      >
        <line
          v-for="th in fitnessThresholds"
          :key="th.label"
          class="spark-threshold"
          x1="0"
          :y1="thresholdY(th.value)"
          x2="120"
          :y2="thresholdY(th.value)"
          :stroke="th.color"
        />
        <polyline v-for="(seg, i) in sparkSegments" :key="i" class="spark-line" :points="seg" />
      </svg>
      <div v-else class="spark-empty">等待 fitness 曲线…</div>
      <div class="spark-legend">
        <span v-for="th in fitnessThresholds" :key="th.label">
          <i :style="{ background: th.color }" />
          {{ th.label }} {{ Math.round(th.value * 100) }}%
        </span>
      </div>
    </div>

    <MatchProbeBody hide-raw />

    <details class="cs-extra" open>
      <summary>SLAM 运行状态</summary>
      <SlamStateBody :show-summary="false" />
    </details>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { state } from '../../ros/app'
import MatchProbeBody from './MatchProbeBody.vue'
import SlamStateBody from './SlamStateBody.vue'

const mapName = computed(() => state.slamState?.map || state.slam.map_name || '—')
const currentMap = computed(() => {
  const name = mapName.value
  if (!name || name === '—') return null
  return state.maps.find((m) => m.name === name) || null
})
const modeText = computed(() => {
  const m = state.slamState?.mode
  if (m === 'localization') return '定位中'
  if (m === 'mapping') return '建图中'
  if (m === 'idle') return '空闲'
  return m || '—'
})
const status = computed(() => state.slamState?.localization?.status || '')
const statusText = computed(() => {
  const s = status.value
  if (s === 'LOCALIZED') return 'LOCALIZED'
  if (s === 'INIT') return 'INIT'
  if (s === 'LOST') return 'LOST'
  return s || '—'
})
const statusClass = computed(() => {
  const s = status.value
  if (s === 'LOCALIZED') return 'ok'
  if (s === 'INIT') return 'warn'
  if (s === 'LOST') return 'bad'
  return ''
})

// fitness 可信 / 退化 / 丢失阈值线（与 SLAM 默认 monitor 配置一致）
const fitnessThresholds = [
  { label: '可信', value: 0.85, color: '#34d399' },
  { label: '退化', value: 0.70, color: '#fbbf24' },
  { label: '丢失', value: 0.60, color: '#f87171' },
] as const

function thresholdY(value: number): number {
  return Number((24 - Math.min(1, Math.max(0, value)) * 24).toFixed(1))
}

// fitness 曲线：1Hz 一个点，null 断开
const sparkSegments = computed(() => {
  const h = state.slamFitnessHistory
  if (h.length < 2) return []
  const n = h.length
  const segs: string[] = []
  let cur: string[] = []
  h.forEach((v, i) => {
    if (v === null) {
      if (cur.length > 1) segs.push(cur.join(' '))
      cur = []
      return
    }
    const y = 24 - Math.min(1, Math.max(0, v)) * 24
    cur.push(`${((i / (n - 1)) * 120).toFixed(1)},${y.toFixed(1)}`)
  })
  if (cur.length > 1) segs.push(cur.join(' '))
  return segs
})

function pct(v: number | null | undefined): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return '—'
  return `${(Math.max(0, Math.min(1, v)) * 100).toFixed(0)}%`
}
</script>

<style scoped>
.cs {
  flex: 1;
  min-height: 0;
  overflow: auto;
  padding: 8px 9px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  font-size: 10.5px;
  color: var(--text);
}
.cs-map {
  padding: 7px 8px;
  border: 1px solid rgba(56, 189, 248, 0.25);
  border-radius: 6px;
  background: rgba(13, 24, 34, 0.72);
}
.cs-map-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 6px;
}
.cs-map-head span {
  color: var(--dim);
  font-size: 9.5px;
}
.cs-map-head b {
  color: #7dd3fc;
  font-size: 11.5px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.cs-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px 10px;
}
.cs-grid > div {
  display: flex;
  flex-direction: column;
  gap: 1px;
  min-width: 0;
}
.cs-grid span {
  font-size: 9px;
  color: var(--dim);
}
.cs-grid b {
  color: #cfe4f5;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.cs-grid b.ok {
  color: #6ee7b7;
}
.cs-grid b.warn {
  color: #fcd34d;
}
.cs-grid b.bad {
  color: #fca5a5;
}
.cs-origin {
  margin-top: 5px;
  color: #6f8396;
  font-size: 9px;
  line-height: 1.4;
}
.cs-spark {
  padding: 6px 8px;
  border: 1px solid rgba(30, 42, 56, 0.8);
  border-radius: 6px;
  background: rgba(8, 14, 21, 0.55);
}
.cs-spark-head {
  display: flex;
  justify-content: space-between;
  gap: 8px;
  color: var(--dim);
  font-size: 9px;
  margin-bottom: 4px;
}
.cs-spark-svg {
  display: block;
  width: 100%;
  height: 44px;
}
.spark-line {
  fill: none;
  stroke: var(--accent);
  stroke-width: 1.3;
  vector-effect: non-scaling-stroke;
}
.spark-threshold {
  stroke-width: 1;
  stroke-dasharray: 3 3;
  opacity: 0.85;
  vector-effect: non-scaling-stroke;
}
.spark-legend {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 10px;
  margin-top: 3px;
  color: #7e91a4;
  font-size: 9px;
}
.spark-legend span {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
}
.spark-legend i {
  display: inline-block;
  width: 8px;
  height: 2px;
  border-radius: 1px;
}
.spark-empty {
  padding: 5px 0;
  color: #54687a;
  font-size: 9.5px;
  text-align: center;
}
.mono {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.cs-extra {
  border-top: 1px dashed rgba(30, 42, 56, 0.8);
  padding-top: 6px;
}
.cs-extra summary {
  cursor: pointer;
  color: var(--dim);
  font-size: 9.5px;
  margin-bottom: 4px;
}
</style>
