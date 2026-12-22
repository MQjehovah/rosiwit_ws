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
        <div>
          <span>TF</span>
          <b>{{ state.frames.length }} frame</b>
        </div>
      </div>
      <div v-if="currentMap" class="cs-origin">
        origin {{ currentMap.origin_x.toFixed(2) }}, {{ currentMap.origin_y.toFixed(2) }} · res
        {{ currentMap.resolution.toFixed(2) }}
      </div>
      <div v-else class="cs-origin">地图列表尚未返回，暂无地图 ID（确认 bridge 已更新并支持地图列表）</div>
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
