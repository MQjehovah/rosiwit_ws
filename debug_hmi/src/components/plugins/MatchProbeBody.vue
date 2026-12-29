<template>
  <div class="mp">
    <div class="badges">
      <span class="badge" :class="modeClass">{{ modeText }}</span>
      <span v-if="isLocalizing" class="badge" :class="statusClass">{{ statusText }}</span>
      <span v-if="isLocalizing" class="badge" :class="fitnessClass">匹配 {{ pct(fitness) }}</span>
      <span v-if="match?.degenerate" class="badge bad">退化</span>
      <span v-if="inCorridor" class="badge warn">长走廊</span>
    </div>

    <div v-if="isLocalizing" class="mp-pose mono">
      x {{ fx(pose?.x) }} · y {{ fx(pose?.y) }} · z {{ fx(pose?.z) }} · yaw {{ fx(pose?.yawDeg, 1) }}°
    </div>

    <div v-if="match" class="mp-section">
      <div class="mp-title">匹配概览</div>
      <div class="mp-grid">
        <div><span>fitness</span><b :class="fitnessClass">{{ fx(match.fitness, 3) }}</b></div>
        <div><span>fitness_base</span><b>{{ fx(match.fitnessBase, 3) }}</b></div>
        <div><span>内点 / 可见</span><b>{{ fint(match.inliers) }} / {{ fint(match.visiblePoints) }}</b></div>
        <div><span>对应 / 支撑</span><b>{{ fint(match.correspondences) }} / {{ pct(match.staticSupport) }}</b></div>
        <div><span>目标</span><b>{{ targetText }}</b></div>
        <div><span>目标点数</span><b>{{ fint(match.targetPoints) }}</b></div>
      </div>
    </div>

    <div v-if="match" class="mp-section">
      <div class="mp-title">位姿协方差（匹配 / 弱轴）</div>
      <div v-if="covView" class="cov-wrap">
        <svg class="cov-svg" viewBox="0 0 120 120" aria-label="2σ 协方差椭圆">
          <rect x="1" y="1" width="118" height="118" rx="6" class="cov-bg" />
          <line x1="60" y1="8" x2="60" y2="112" class="cov-axis" />
          <line x1="8" y1="60" x2="112" y2="60" class="cov-axis" />
          <ellipse
            cx="60"
            cy="60"
            :rx="covView.rx"
            :ry="covView.ry"
            :transform="`rotate(${covView.angleDeg} 60 60)`"
            class="cov-ellipse"
            :class="{ warn: covView.large }"
          />
          <line
            v-if="covView.weak"
            x1="60"
            y1="60"
            :x2="60 + covView.weak[0] * 42"
            :y2="60 - covView.weak[1] * 42"
            class="cov-weak"
          />
          <circle cx="60" cy="60" r="2.5" class="cov-center" />
        </svg>
        <div class="cov-vals">
          <div><span>σx</span><b>{{ fx(covView.sx, 3) }} m</b></div>
          <div><span>σy</span><b>{{ fx(covView.sy, 3) }} m</b></div>
          <div><span>σyaw</span><b>{{ fx(covView.syawDeg, 2) }}°</b></div>
          <div><span>σroll / σpitch</span><b>{{ fx(covView.srollDeg, 2) }}° / {{ fx(covView.spitchDeg, 2) }}°</b></div>
          <div><span>协方差 xy</span><b>{{ fx(covView.covXY, 4) }} m²</b></div>
          <div><span>弱轴方向</span><b>{{ fx(weakDirDeg, 1) }}°</b></div>
        </div>
      </div>
      <div v-else class="mp-note">
        当前 SLAM 节点未提供 6×6 位姿协方差（需要新版节点）；可先看弱轴不确定度与 trans_ratio。
      </div>
      <div class="mp-grid">
        <div><span>trans_ratio</span><b>{{ fx(match.transRatio, 3) }}</b></div>
        <div><span>弱轴 σ</span><b>{{ fx(match.transSigmaAxisM, 3) }} m</b></div>
        <div v-if="match.smallestEigRatio !== null"><span>eig_min/max</span><b>{{ fx(match.smallestEigRatio, 4) }}</b></div>
        <div v-if="match.residual !== null"><span>residual</span><b>{{ fx(match.residual, 4) }} m</b></div>
        <div v-if="match.rmse !== null"><span>rmse</span><b>{{ fx(match.rmse, 4) }} m</b></div>
        <div v-if="match.iterations !== null"><span>迭代</span><b>{{ match.iterations }}<template v-if="match.timeLimited">（限时）</template></b></div>
        <div v-if="match.solverMs !== null"><span>求解 / 评估</span><b>{{ fx(match.solverMs, 1) }} / {{ fx(match.evalMs, 1) }} ms</b></div>
      </div>
    </div>

    <div v-if="fusion" class="mp-section">
      <div class="mp-title">融合 / 观测更新</div>
      <div class="mp-grid">
        <div><span>融合</span><b>{{ sw?.poseFusion || '—' }}</b></div>
        <div><span>接受 / 拒绝(χ²)</span><b>{{ fusion.accepted ?? '—' }} / {{ fusion.rejectedChi2 ?? '—' }}</b></div>
        <div><span>last χ²</span><b>{{ fx(fusion.lastChi2, 2) }}</b></div>
        <div><span>相对 χ² / 残差</span><b>{{ fx(fusion.lastRelChi2, 2) }} / {{ fx(fusion.lastRelResidualM, 4) }} m</b></div>
        <div><span>gain T / R</span><b>{{ fx(fusion.gainTrans, 2) }} / {{ fx(fusion.gainRot, 2) }}</b></div>
        <div><span>gain yaw</span><b>{{ fx(fusion.gainYaw, 3) }}</b></div>
        <div><span>应用 T / R</span><b>{{ fx(fusion.appliedTransM, 4) }} m / {{ fx(fusion.appliedRotDeg, 2) }}°</b></div>
        <div><span>odom 权重</span><b>{{ fx(fusion.odomWeight, 2) }}</b></div>
        <div><span>方向增益 弱/强</span><b>{{ fx(fusion.dirGainWeak, 2) }} / {{ fx(fusion.dirGainStrong, 2) }}</b></div>
        <div><span>方向 χ²</span><b>{{ fx(fusion.dirChi2Trans, 2) }}</b></div>
        <div><span>shadow ΔT</span><b>{{ fx(fusion.shadowTransDiffM, 4) }} m</b></div>
        <div><span>锚连续 正常/弱</span><b>{{ anchor?.okStreak ?? '—' }} / {{ anchor?.weakStreak ?? '—' }}</b></div>
      </div>
    </div>

    <div v-if="corridor" class="mp-section">
      <div class="mp-title">走廊 / 重定位</div>
      <div class="mp-grid">
        <div><span>走廊状态</span><b :class="{ warn: corridor.inLongCorridor }">{{ corridor.state || '—' }}</b></div>
        <div><span>沿轴里程</span><b>{{ fx(corridor.axisTravelM, 2) }} m</b></div>
        <div><span>距上次锚</span><b>{{ fx(corridor.sinceAnchorM, 2) }} m</b></div>
        <div><span>重定位器</span><b>{{ sw?.relocalizer || '—' }}</b></div>
      </div>
    </div>

    <div v-if="coreError" class="mp-note bad">{{ coreError }}</div>
    <details v-if="!hideRaw" class="sub">
      <summary>原始 /slam/debug/state</summary>
      <pre class="diag-pre">{{ state.slamStateRaw }}</pre>
    </details>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { state } from '../../ros/app'

defineProps<{ hideRaw?: boolean }>()

const s = computed(() => state.slamState)
const loc = computed(() => s.value?.localization)
const match = computed(() => loc.value?.match)
const pose = computed(() => loc.value?.pose)
const sw = computed(() => loc.value?.switches)
const fusion = computed(() => loc.value?.fusion)
const anchor = computed(() => loc.value?.anchor)
const corridor = computed(() => loc.value?.corridor)
const coreError = computed(() => s.value?.coreError)

const modeText = computed(() => {
  const m = s.value?.mode
  if (m === 'localization') return '定位模式'
  if (m === 'mapping') return '建图中'
  if (m === 'idle') return '空闲'
  return m || '—'
})
const modeClass = computed(() => (s.value?.mode ? 'ok' : 'ghost'))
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
const inCorridor = computed(() => isLocalizing.value && corridor.value?.inLongCorridor === true)
const targetText = computed(() => {
  const m = match.value
  if (!m) return '—'
  return m.targetSource === 'joint' ? '底图∪子图' : '底图/工作图'
})

const weakDirDeg = computed(() => {
  const d = match.value?.transWeakDir || []
  if (d.length < 2) return null
  return (Math.atan2(d[1], d[0]) * 180) / Math.PI
})

const covView = computed(() => {
  const c = match.value?.covariance
  if (!c || c.matrix.length < 36) return null
  const m = c.matrix
  const f = (i: number) => m[i] || 0
  // order: [rot(3), trans(3)] = [roll,pitch,yaw,x,y,z]
  const a = f(3 * 6 + 3)
  const b = f(3 * 6 + 4)
  const d = f(4 * 6 + 4)
  const tr = a + d
  const det = a * d - b * b
  const disc = Math.sqrt(Math.max(0, (tr * tr) / 4 - det))
  const l1 = Math.max(0, tr / 2 + disc)
  const l2 = Math.max(0, tr / 2 - disc)
  const r1 = Math.sqrt(l1)
  const r2 = Math.sqrt(l2)
  const maxR = Math.max(r1 * 2, r2 * 2, 0.02)
  const scale = 48 / maxR
  const dig = (i: number) => Math.sqrt(Math.max(0, f(i * 6 + i)))
  const sigX = dig(3)
  const sigY = dig(4)
  const sigYaw = dig(2)
  const weak = match.value?.transWeakDir?.length === 2 ? match.value.transWeakDir : null
  return {
    sx: sigX,
    sy: sigY,
    syawDeg: (sigYaw * 180) / Math.PI,
    srollDeg: (dig(0) * 180) / Math.PI,
    spitchDeg: (dig(1) * 180) / Math.PI,
    covXY: b,
    rx: Math.max(2, r1 * 2 * scale),
    ry: Math.max(2, r2 * 2 * scale),
    angleDeg: (0.5 * Math.atan2(2 * b, a - d) * 180) / Math.PI,
    weak: weak ? [weak[0], weak[1]] : null,
    large: maxR > 3,
  }
})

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
</script>

<style scoped>
.mp {
  padding: 8px 9px;
  display: flex;
  flex-direction: column;
  gap: 7px;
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
  font-variant-numeric: tabular-nums;
}
.mp-pose {
  color: #cfe4f5;
  font-size: 11px;
}
.mp-section {
  padding-top: 6px;
  border-top: 1px dashed rgba(30, 42, 56, 0.8);
}
.mp-title {
  font-size: 9.5px;
  color: var(--dim);
  margin-bottom: 5px;
}
.mp-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px 10px;
}
.mp-grid > div {
  display: flex;
  flex-direction: column;
  gap: 1px;
  min-width: 0;
}
.mp-grid span {
  font-size: 9px;
  color: var(--dim);
}
.mp-grid b {
  color: #cfe4f5;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.mp-grid b.ok {
  color: #6ee7b7;
}
.mp-grid b.warn {
  color: #fcd34d;
}
.mp-grid b.bad {
  color: #fca5a5;
}
.mp-note {
  padding: 5px 7px;
  border: 1px dashed #2a3d4f;
  border-radius: 4px;
  color: #8fa7bb;
  font-size: 10px;
  line-height: 1.5;
}
.mp-note.bad {
  color: #fca5a5;
  border-color: rgba(248, 113, 113, 0.4);
}
.cov-wrap {
  display: flex;
  gap: 8px;
  align-items: center;
  margin-bottom: 6px;
}
.cov-svg {
  flex: none;
  width: 110px;
  height: 110px;
  border-radius: 6px;
  background: #080e15;
  border: 1px solid var(--line);
}
.cov-bg {
  fill: #080e15;
  stroke: #1d2c3a;
}
.cov-axis {
  stroke: #1d2c3a;
  stroke-width: 1;
}
.cov-ellipse {
  fill: rgba(56, 189, 248, 0.16);
  stroke: #38bdf8;
  stroke-width: 1.5;
}
.cov-ellipse.warn {
  fill: rgba(251, 191, 36, 0.15);
  stroke: #fbbf24;
}
.cov-weak {
  stroke: #fbbf24;
  stroke-width: 1.6;
  stroke-dasharray: 3 2;
}
.cov-center {
  fill: #fbbf24;
}
.cov-vals {
  flex: 1;
  min-width: 0;
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 3px 8px;
  font-size: 9.5px;
}
.cov-vals > div {
  display: flex;
  flex-direction: column;
  min-width: 0;
}
.cov-vals span {
  color: var(--dim);
}
.cov-vals b {
  color: #cfe4f5;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-weight: 500;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.sub summary {
  cursor: pointer;
  font-size: 10px;
  color: var(--dim);
}
.diag-pre {
  max-height: 220px;
  overflow: auto;
  margin: 4px 0 0;
  padding: 6px;
  border-radius: 4px;
  background: #080e15;
  border: 1px solid var(--line);
  color: #9fb4c7;
  font-size: 9.5px;
  white-space: pre-wrap;
  word-break: break-all;
}
</style>
