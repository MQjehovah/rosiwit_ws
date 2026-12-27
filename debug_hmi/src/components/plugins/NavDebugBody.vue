<template>
  <div class="nd">
    <div class="badges">
      <span class="badge" :class="stateClass">{{ nd.state }}</span>
      <span v-if="nd.goalStatus" class="badge" :class="goalClass">{{ nd.goalStatus }}</span>
      <span class="badge" :class="safetyClass">安全 {{ nd.safety.state }}</span>
      <span v-if="nd.planner.fallback" class="badge warn" title="主 planner 失败后用了回退规划">回退规划</span>
      <span v-if="recoveryActive" class="badge bad">恢复 {{ recoveryStageText }}</span>
    </div>

    <div v-if="nd.pose.x !== null && nd.pose.y !== null" class="mono pose">
      x {{ f2(nd.pose.x) }} · y {{ f2(nd.pose.y) }} · yaw {{ deg(nd.pose.yaw) }}°
    </div>

    <dl class="kv2">
      <dt>任务</dt>
      <dd>{{ nd.taskActive ? '进行中' : '空闲' }} · {{ nd.planning ? '规划中' : '未规划' }}{{ nd.paused ? ' · 暂停' : '' }}</dd>
      <dt>速度 指令/实际</dt>
      <dd>
        {{ f2(nd.velocity.cmdV) }} m/s · {{ f2(nd.velocity.cmdW) }} rad/s
        <span class="dim">/ {{ f2(nd.velocity.v) }} · {{ f2(nd.velocity.w) }}</span>
      </dd>
      <dt>规划器 / 控制器</dt>
      <dd :title="`${nd.planner.name} · ${nd.planner.profile} · ${nd.planner.controller}`">
        {{ nd.planner.name || '—' }} · {{ nd.planner.profile || '—' }} · {{ nd.planner.controller || '—' }}
      </dd>
      <dt>规划</dt>
      <dd>
        {{ f1(nd.planner.planMs) }} ms · {{ int(nd.planner.pathPoints) }} 点 · 最大转角
        {{ f1(nd.planner.pathTurnDeg) }}°
      </dd>
      <dt>路径 / 目标</dt>
      <dd>
        {{ nd.path.length }} 个显示点 · 目标
        {{ nd.goal.valid && nd.goal.x !== null ? `(${f1(nd.goal.x)}, ${f1(nd.goal.y)})` : '—' }}
      </dd>
      <dt>重规划</dt>
      <dd>{{ int(nd.recovery.replanCount) }} 次 · 失败 {{ int(nd.recovery.replanFail) }}</dd>
      <dt>定位健康</dt>
      <dd :title="`loc_status ${nd.localization.locStatus ?? '—'} · source age ${f1(nd.localization.sourceAge)}s`">
        <b :class="healthClass">{{ nd.localization.health }}</b>
        · scale {{ f2(nd.localization.scale) }} · 匹配 {{ pct(nd.localization.matching) }}
      </dd>
      <dt>Footprint</dt>
      <dd>
        {{ nd.planner.footprintAware ? '真实轮廓' : '圆模型' }} · {{ nd.footprint.length }} 顶点 ·
        r={{ f2(nd.planner.inflationRadius) }} m 膨胀
      </dd>
    </dl>

    <div class="box" :class="safetyBoxClass">
      <div class="box-title">
        <span>安全监控</span>
        <span>
          STOP {{ int(nd.safety.stopCount) }}/{{ int(nd.safety.threshold) }} · 减速
          {{ int(nd.safety.slowCount) }} · 点 {{ int(nd.safety.pointCount) }}
        </span>
      </div>
      <div class="box-row">
        <span>
          输出缩放 <b :class="nd.safety.scale === 0 ? 'bad' : ''">{{ f2(nd.safety.scale) }}</b>
        </span>
        <span>
          几何 <b>{{ nd.safety.dynamic ? '动态' : '固定' }}</b>
          <i v-if="nd.safety.geometryKind">({{ nd.safety.geometryKind }})</i>
        </span>
        <span v-if="nd.safety.stopPolygon.length">
          <b class="bad">STOP 区</b>
        </span>
        <span v-if="nd.safety.slowPolygon.length">
          <b class="warn">SLOW 区</b>
        </span>
      </div>
    </div>

    <div v-if="nd.coverage.active || nd.coverage.ready" class="box">
      <div class="box-title">
        <span>覆盖清洁</span>
        <span class="badge" :class="nd.coverage.partial ? 'warn' : ''">{{ nd.coverage.state || '—' }}</span>
        <span>{{ pct(nd.coverage.rate) }}</span>
      </div>
      <div class="bar">
        <i :style="{ width: `${Math.max(0, Math.min(100, (nd.coverage.rate ?? 0) * 100))}%` }" />
      </div>
      <div class="box-row">
        <span>已覆 {{ int(nd.coverage.covered) }}</span>
        <span>未覆 {{ int(nd.coverage.uncovered) }}</span>
        <span>阻塞 {{ int(nd.coverage.blocked) }}</span>
        <span>障碍 {{ int(nd.coverage.obstacle) }}</span>
        <span>扫宽 {{ f2(nd.coverage.sweepWidth) }} m</span>
      </div>
      <div v-if="nd.coverage.completionReason" class="box-row">
        <span>原因 <b>{{ nd.coverage.completionReason }}</b></span>
        <span v-if="nd.coverage.toolOffsetX || nd.coverage.toolOffsetY">
          工具偏移 ({{ f2(nd.coverage.toolOffsetX) }}, {{ f2(nd.coverage.toolOffsetY) }}) m
        </span>
      </div>
    </div>

    <div v-if="nd.edge.enabled" class="box">
      <div class="box-title">
        <span>贴边清洁</span>
        <span class="badge" :class="nd.edge.active ? (nd.edge.tracking ? 'ok' : 'warn') : 'ghost'">
          {{ nd.edge.active ? (nd.edge.tracking ? '跟踪中' : '搜索中') : '未启用' }}
        </span>
        <span v-if="nd.edge.side">侧 {{ nd.edge.side > 0 ? '左' : '右' }}</span>
      </div>
      <div class="box-row">
        <span>
          间隙 <b>{{ f2(nd.edge.gap) }}</b> m · 置信度 <b>{{ pct(nd.edge.confidence) }}</b>
        </span>
        <span v-if="nd.edge.reason">原因 <b>{{ nd.edge.reason }}</b></span>
      </div>
    </div>

    <details class="sub">
      <summary>原始 /nav/debug/state</summary>
      <pre class="diag-pre">{{ state.navDebugRaw }}</pre>
    </details>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { state } from '../../ros/app'
import type { NavDebugState } from '../../ros/navDebug'

const nd = computed<NavDebugState>(() => state.navDebug as NavDebugState)

const recoveryActive = computed(() => (nd.value.recovery.stage ?? 0) > 0 || (nd.value.recovery.attempts ?? 0) > 0)
const recoveryStageText = computed(() => {
  const s = nd.value.recovery.stage
  const stages = ['—', 'CLEAR', 'SPIN', 'WAIT', 'PLANNING', 'FOLLOW']
  return (s !== null && stages[s]) || String(s ?? '—')
})

const stateClass = computed(() => {
  const s = nd.value.state || ''
  if (s.startsWith('FAILED') || s === 'STOPPED' || s === 'LOST') return 'bad'
  if (s.startsWith('WAIT') || s === 'PLANNING' || s === 'RECOVERY') return 'warn'
  if (s === 'NAVIGATING' || s === 'COVERING' || s === 'DONE' || s === 'SUCCEEDED') return 'ok'
  return 'ghost'
})
const goalClass = computed(() => {
  const g = nd.value.goalStatus || ''
  if (g === 'SUCCEEDED' || g === 'EXECUTING' || g === 'ACCEPTED') return g === 'SUCCEEDED' ? 'ok' : ''
  if (g.startsWith('FAILED') || g.includes('TIMEOUT') || g.includes('CANCEL') || g.startsWith('STOPPED')) return 'bad'
  return 'ghost'
})
const safetyClass = computed(() => {
  const s = nd.value.safety.state || 'PASS'
  if (s === 'PASS') return nd.value.safety.enabled ? 'ok' : 'ghost'
  if (s === 'APPROACH' || s === 'SLOWDOWN') return 'warn'
  if (s === 'STOP' || s.includes('BLOCKED') || s.includes('LOST') || s.includes('STALE') || s === 'INVALID' || s === 'NO_POSE') return 'bad'
  return ''
})
const safetyBoxClass = computed(() => (safetyClass.value === 'bad' ? 'bad' : ''))
const healthClass = computed(() => {
  const h = nd.value.localization.health
  if (h === 'READY') return 'ok'
  if (h === 'LIMITED' || h === 'HOLD') return 'warn'
  if (h === 'LOST') return 'bad'
  return ''
})

function hasNum(v: number | null | undefined): v is number {
  return typeof v === 'number' && Number.isFinite(v)
}
function f1(v: number | null | undefined): string {
  return hasNum(v) ? v.toFixed(1) : '—'
}
function f2(v: number | null | undefined): string {
  return hasNum(v) ? v.toFixed(2) : '—'
}
function int(v: number | null | undefined): string {
  return hasNum(v) ? String(Math.round(v)) : '—'
}
function pct(v: number | null | undefined): string {
  return hasNum(v) ? `${(Math.max(0, Math.min(1, v)) * 100).toFixed(0)}%` : '—'
}
function deg(v: number | null | undefined): string {
  return hasNum(v) ? ((v * 180) / Math.PI).toFixed(1) : '—'
}
</script>

<style scoped>
.nd {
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
  color: #9fc4dc;
  font-variant-numeric: tabular-nums;
}
.pose {
  font-size: 10.5px;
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
.dim {
  color: var(--dim);
}
.box {
  padding: 5px 7px;
  border: 1px solid var(--line);
  border-radius: 5px;
  background: rgba(11, 20, 29, 0.5);
  font-size: 10px;
  line-height: 1.5;
  color: #b9cedf;
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.box.bad {
  border-color: rgba(248, 113, 113, 0.4);
  background: rgba(80, 20, 20, 0.18);
  color: #d6b3b3;
}
.box-title {
  color: #7e91a4;
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
  align-items: center;
}
.box-row {
  display: flex;
  gap: 10px;
  flex-wrap: wrap;
  font-variant-numeric: tabular-nums;
}
.box-row b {
  font-weight: 600;
  color: var(--text);
}
.box-row b i {
  font-style: normal;
  color: var(--dim);
}
.bad {
  color: #fca5a5;
}
.warn {
  color: #fcd34d;
}
.ok {
  color: #6ee7b7;
}
.bar {
  height: 6px;
  border-radius: 3px;
  background: #10202c;
  overflow: hidden;
}
.bar i {
  display: block;
  height: 100%;
  border-radius: 3px;
  background: #38bdf8;
  transition: width 0.25s linear;
}
.sub {
  margin-top: 0;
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
