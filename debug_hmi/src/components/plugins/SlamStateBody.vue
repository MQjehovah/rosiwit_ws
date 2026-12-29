<template>
  <div class="ss">
    <template v-if="showSummary !== false">
    <div class="badges">
      <span class="badge" :class="modeClass">{{ modeText }}</span>
      <span v-if="isLocalizing" class="badge" :class="statusClass">{{ statusText }}</span>
      <span v-if="isLocalizing" class="badge" :class="fitnessClass" title="当前帧匹配度 (match.fitness)">
        匹配 {{ pct(fitness) }}
      </span>
      <span v-if="inCorridor" class="badge warn" title="corridor.state = Corridor: 沿走廊方向不可观测">长走廊</span>
      <span v-if="overloaded" class="badge bad" title="跟踪线程处理不过来, 正在丢传感器帧 (里程计有发散风险)">
        跟踪线程被打爆
      </span>
      <span v-if="diverged" class="badge bad" title="前端状态物理上不可能; 本会话不会被并入旧图">建图发散</span>
    </div>

    <div v-if="isLocalizing" class="mono pose" :title="`z ${fx(loc?.pose.z, 3)} m`">
      x {{ fx(loc?.pose.x) }} · y {{ fx(loc?.pose.y) }} · yaw {{ fx(loc?.pose.yawDeg, 1) }}°
    </div>

    <div v-if="sw" class="chips">
      <span class="chip" :class="{ on: sw.sessionSubmap }" title="会话子图 (localization.session_map.enabled)">会话子图</span>
      <span class="chip" :class="{ on: sw.selfUpdate }" title="地图自更新: 配了维护器且不是影子模式">自更新</span>
      <span class="chip" :class="{ on: sw.selfUpdateShadow }" title="影子模式: 维护器在跑, 但只统计、不落盘">自更新·影子</span>
      <span class="chip" :class="{ on: sw.submapBridgeActive }" title="当前匹配目标 = 底图 ∪ 会话子图">桥接中</span>
      <span class="chip" :class="{ on: sw.corridorRelock }" title="长走廊里沿弱轴重新搜索 (corridor.relock_enabled)">沿廊重锁</span>
      <span class="chip" :class="{ on: sw.dynamicRemoval }" title="动态点剔除 (experimental.dynamic_removal)">动态剔除</span>
      <span class="chip" :class="{ on: sw.absolute || features?.absolute === true }" title="绝对约束: 反光板 / 2D 激光 / UWB">绝对约束</span>
      <span class="chip" :class="{ on: features?.elevator2d === 'amcl' }" title="电梯期间的 2D 激光定位 (localization.elevator.mode)">
        电梯 2D{{ features?.elevator2d === 'amcl' ? '' : ' 关' }}
      </span>
    </div>

    <div v-if="sparkSegments.length" class="spark-wrap">
      <svg class="spark" viewBox="0 0 120 24" preserveAspectRatio="none">
        <line class="spark-threshold" x1="0" y1="4.8" x2="120" y2="4.8" />
        <polyline v-for="(seg, i) in sparkSegments" :key="i" class="spark-line" :points="seg" />
      </svg>
      <span class="spark-label">{{ sparkSeconds }}s</span>
    </div>
    <div v-else class="spark-empty">等待匹配度曲线…</div>

    <dl v-if="match" class="kv2">
      <dt>匹配目标</dt>
      <dd :title="match.targetSource === 'joint' ? '底图 ∪ 会话子图' : '只对底图 (工作图)'">
        {{ match.targetSource === 'joint' ? '底图∪子图' : '底图' }} · {{ fint(match.targetPoints) }} 点
        <template v-if="match.sessionMapPoints">（子图 {{ fint(match.sessionMapPoints) }}）</template>
      </dd>
      <dt>内点 / 可见</dt>
      <dd>{{ fint(match.inliers) }} / {{ fint(match.visiblePoints) }} · 支撑 {{ pct(match.staticSupport) }}</dd>
      <dt>基线</dt>
      <dd :title="match.fitnessBase === null ? '还没算出来 (后台每秒探测一次)' : '当前扫描对底图的支撑 (后台探测)'">
        {{ pct(match.fitnessBase) }}
      </dd>
      <dt>沿廊不确定度</dt>
      <dd :title="`平移可观测性 trans_ratio=${fx(match.transRatio, 2)}`">
        {{ match.transSigmaAxisM === null ? '—' : `${fx(match.transSigmaAxisM, 2)} m` }}
        <template v-if="match.degenerate"> · 退化</template>
      </dd>
      <dt>融合 / 重定位</dt>
      <dd>{{ sw?.poseFusion || '—' }} / {{ sw?.relocalizer || '—' }}</dd>
      <dt v-if="anchor">锚</dt>
      <dd v-if="anchor" :title="anchor.reanchorValid ? '重锚提案可用' : '没有重锚提案'">
        连续正常 {{ anchor.okStreak ?? '—' }} · 连续弱 {{ anchor.weakStreak ?? '—' }}
      </dd>
    </dl>
    </template>

    <div v-if="tracking" class="box" :class="overloaded ? 'bad' : ''">
      <div class="box-title">跟踪线程（上一秒）</div>
      <div class="box-row">
        <span>丢帧 <b :class="{ bad: (tracking.droppedFrames ?? 0) > 0 }">{{ tracking.droppedFrames ?? '—' }}</b></span>
        <span>积压 <b>{{ tracking.backlog ?? '—' }}<i>/{{ tracking.backlogCapacity ?? '—' }}</i></b>（峰值 {{ tracking.backlogPeak ?? '—' }}）</span>
      </div>
      <div class="box-row">
        <span title="等核心锁: 别的线程占着跟踪线程要的锁">等锁 <b>{{ fx(tracking.coreLockWaitMs, 1) }}</b> ms</span>
        <span title="处理耗时 (含被抢占)">处理 <b>{{ fx(tracking.busyMs, 1) }}</b> ms</span>
        <span title="本线程真正用到的 CPU; 处理远大于 CPU = 抢不到 CPU">CPU <b>{{ fx(tracking.cpuMs, 1) }}</b> ms</span>
        <span>IMU <b>{{ tracking.imuProcessed ?? '—' }}</b>/s · 雷达 <b>{{ tracking.lidarProcessed ?? '—' }}</b>/s</span>
      </div>
    </div>

    <dl v-if="mapping" class="kv2">
      <dt>建图</dt>
      <dd>
        关键帧 {{ mapping.keyframes ?? '—' }} · 扩展会话 {{ mapping.extendSession ? '是' : '否' }}
        <template v-if="mapping.diverged"> · <b class="bad">已发散</b></template>
      </dd>
    </dl>

    <dl v-if="mapUpdate" class="kv2">
      <dt>地图更新</dt>
      <dd :title="mapUpdate.events.lastSaveError ? `上次错误: ${mapUpdate.events.lastSaveError}` : ''">
        落盘 {{ mapUpdate.events.saveOk ?? '—' }}/{{ mapUpdate.events.saveRequested ?? '—' }}
        <b v-if="(mapUpdate.events.saveFailed ?? 0) > 0" class="bad">（失败 {{ mapUpdate.events.saveFailed }}）</b>
        · 版本 {{ mapUpdate.mapVersion.geometry ?? '—' }}/{{ mapUpdate.mapVersion.weight ?? '—' }}/{{ mapUpdate.mapVersion.evidence ?? '—' }}
      </dd>
    </dl>

    <dl v-if="memory" class="kv2">
      <dt>内存</dt>
      <dd>模型 {{ fx(memory.model.pointsMb, 0) }} MB · 底图 {{ fx(memory.store.pointsMb, 0) }} MB</dd>
    </dl>

    <div v-if="config" class="box">
      <div class="box-title">
        生效配置
        <span v-if="config.siteState === 'applied'" class="ok">现场覆盖 {{ config.overridesApplied ?? 0 }} 项</span>
        <span v-else-if="config.siteState === 'invalid'" class="bad">现场配置文件无效，已用出厂默认</span>
        <span v-else>仅出厂默认</span>
      </div>
      <div class="box-row wrap" :title="config.factoryDefaults">出厂 {{ baseName(config.factoryDefaults) }}</div>
      <div v-if="config.siteFile" class="box-row wrap" :title="config.siteFile">现场 {{ baseName(config.siteFile) }}</div>
      <div v-for="k in config.unknownKeys" :key="`u-${k}`" class="box-line warn" :title="k">
        出厂默认里没有：{{ k }}
      </div>
      <div v-for="k in config.rejectedKeys" :key="`r-${k}`" class="box-line bad" :title="k">
        未应用：{{ k }}
      </div>
      <div v-if="config.error" class="box-line bad">{{ config.error }}</div>
    </div>

    <div v-if="coreError" class="box bad"><div class="box-line">{{ coreError }}</div></div>

    <details class="sub">
      <summary>原始 /slam/debug/state</summary>
      <pre class="diag-pre">{{ state.slamStateRaw }}</pre>
    </details>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { state } from '../../ros/app'

defineProps<{ showSummary?: boolean }>()

const s = computed(() => state.slamState)
const loc = computed(() => s.value?.localization)
const sw = computed(() => loc.value?.switches)
const match = computed(() => loc.value?.match)
const anchor = computed(() => loc.value?.anchor)
const mapUpdate = computed(() => loc.value?.mapUpdate)
const memory = computed(() => loc.value?.memory)
const mapping = computed(() => s.value?.mapping)
const tracking = computed(() => s.value?.tracking)
const features = computed(() => s.value?.features)
const config = computed(() => s.value?.config)
const coreError = computed(() => s.value?.coreError)

const modeText = computed(() => {
  const m = s.value?.mode
  if (m === 'localization') return '定位模式'
  if (m === 'mapping') return '建图中'
  if (m === 'idle') return '空闲'
  return m || '—'
})
const modeClass = computed(() => (s.value?.mode ? 'ok' : 'ghost'))
// 建图 / 空闲时核心给的是占位值, 定位相关的行不显示
const isLocalizing = computed(() => s.value?.mode === 'localization' && !!loc.value && loc.value.status !== '')
const statusText = computed(() => {
  const t = loc.value?.status
  if (t === 'LOCALIZED') return '定位正常'
  if (t === 'INIT') return '初始化 / 恢复中'
  if (t === 'LOST') return '定位丢失'
  return t || '—'
})
const statusClass = computed(() => {
  const t = loc.value?.status
  if (t === 'LOCALIZED') return 'ok'
  if (t === 'INIT') return 'warn'
  if (t === 'LOST') return 'bad'
  return 'ghost'
})
const fitness = computed(() => match.value?.fitness ?? null)
const fitnessClass = computed(() => {
  const f = fitness.value
  if (f === null) return 'ghost'
  if (f >= 0.85) return 'ok'
  if (f >= 0.6) return 'warn'
  return 'bad'
})
const inCorridor = computed(() => isLocalizing.value && loc.value?.corridor.inLongCorridor === true)
const overloaded = computed(() => tracking.value?.overloaded === true)
const diverged = computed(() => mapping.value?.diverged === true)

// 匹配度曲线: 1 Hz 一点 (180 点 = 3 分钟)。没有值的点断开线, 不连过去。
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
const sparkSeconds = computed(() => state.slamFitnessHistory.length)

function fx(v: number | null | undefined, digits = 2): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return '—'
  return v.toFixed(digits)
}
function pct(v: number | null | undefined): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return '—'
  return `${(Math.max(0, Math.min(1, v)) * 100).toFixed(0)}%`
}
function fint(v: number | null | undefined): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return '—'
  return Math.round(v).toLocaleString('en-US')
}
function baseName(p: string): string {
  const i = p.lastIndexOf('/')
  return i >= 0 ? p.slice(i + 1) : p
}
</script>

<style scoped>
.ss {
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.badges {
  display: flex;
  gap: 5px;
  flex-wrap: wrap;
}
.badge {
  font-size: 10.5px;
  padding: 2px 7px;
  border-radius: 4px;
  border: 1px solid var(--line);
  color: var(--text);
  background: #0e1620;
}
.badge.ok {
  color: #6ee7b7;
  border-color: rgba(52, 211, 153, 0.45);
  background: rgba(52, 211, 153, 0.1);
}
.badge.warn {
  color: #fcd34d;
  border-color: rgba(251, 191, 36, 0.45);
  background: rgba(251, 191, 36, 0.1);
}
.badge.bad {
  color: #fca5a5;
  border-color: rgba(248, 113, 113, 0.5);
  background: rgba(248, 113, 113, 0.12);
}
.badge.ghost {
  color: var(--dim);
}
.mono {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.pose {
  font-size: 11px;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}
.chips {
  display: flex;
  gap: 4px;
  flex-wrap: wrap;
}
.chip {
  font-size: 10px;
  padding: 1px 6px;
  border-radius: 9px;
  border: 1px solid #223243;
  color: #5f7488;
  background: transparent;
  white-space: nowrap;
  cursor: default;
}
.chip.on {
  color: #7dd3fc;
  border-color: rgba(56, 189, 248, 0.45);
  background: rgba(56, 189, 248, 0.1);
}
.spark-wrap {
  position: relative;
}
.spark {
  display: block;
  width: 100%;
  height: 54px;
}
.spark-line {
  fill: none;
  stroke: var(--accent);
  stroke-width: 1.3;
  vector-effect: non-scaling-stroke;
}
.spark-threshold {
  stroke: rgba(251, 191, 36, 0.45);
  stroke-width: 1;
  stroke-dasharray: 3 3;
}
.spark-label {
  position: absolute;
  right: 1px;
  top: -4px;
  font-size: 9px;
  color: #54687a;
}
.spark-empty {
  padding: 5px 0;
  border-top: 1px dashed var(--line);
  border-bottom: 1px dashed var(--line);
  color: #54687a;
  font-size: 10px;
  text-align: center;
}
.kv2 {
  display: grid;
  grid-template-columns: auto minmax(0, 1fr);
  gap: 3px 8px;
  margin: 0;
  font-size: 10.5px;
  align-items: baseline;
}
.kv2 dt {
  color: var(--dim);
  white-space: nowrap;
}
.kv2 dd {
  margin: 0;
  color: var(--text);
  font-variant-numeric: tabular-nums;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.box {
  padding: 5px 7px;
  border: 1px solid var(--line);
  border-radius: 5px;
  background: rgba(11, 20, 29, 0.5);
  font-size: 10px;
  line-height: 1.5;
  color: #b9cedf;
}
.box.bad {
  border-color: rgba(248, 113, 113, 0.4);
  background: rgba(80, 20, 20, 0.18);
  color: #d6b3b3;
}
.box-title {
  color: #7e91a4;
  margin-bottom: 2px;
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
}
.box-title .ok {
  color: #6ee7b7;
}
.box-row {
  display: flex;
  gap: 10px;
  flex-wrap: wrap;
  font-variant-numeric: tabular-nums;
}
.box-row.wrap {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  display: block;
}
.box-row b {
  font-weight: 600;
  color: var(--text);
}
.box-row b i {
  font-style: normal;
  color: var(--dim);
}
.box-line {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.box-line.warn {
  color: #fcd34d;
}
.box-line.bad,
b.bad,
.bad {
  color: #fca5a5;
}
.sub {
  margin-top: 2px;
}
.sub summary {
  cursor: pointer;
  color: #5f7488;
  font-size: 10px;
  list-style: none;
}
.sub summary::-webkit-details-marker {
  display: none;
}
.diag-pre {
  max-height: 260px;
  overflow: auto;
  margin: 5px 0 0;
  padding: 5px 7px;
  background: #080f16;
  border: 1px solid var(--line);
  border-radius: 4px;
  color: #9fb4c7;
  font-size: 10px;
  line-height: 1.45;
  white-space: pre;
}
</style>
