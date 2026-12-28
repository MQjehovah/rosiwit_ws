<template>
  <div class="tool-body">
    <div class="tool-meta">
      当前地图：{{ state.slam.map_name || '—' }} · 设备：{{ state.robotShadow?.device_id || '—' }}
    </div>
    <div class="tool-row">
      <select v-model="selectedMapUuid" class="tool-select tool-grow">
        <option value="">选择地图…</option>
        <option v-for="m in state.maps" :key="m.uuid" :value="m.uuid">
          {{ m.name }}{{ m.current ? '（当前）' : '' }} · {{ m.uuid }}
        </option>
      </select>
      <button
        class="btn tiny"
        :disabled="state.mapsLoading || state.status !== 'open'"
        @click="doRefreshMaps"
      >
        {{ state.mapsLoading ? '读取中…' : '刷新' }}
      </button>
    </div>
    <div v-if="selectedMap" class="tool-meta tool-mono">
      UUID：{{ selectedMap.uuid }} · origin：{{ selectedMap.origin_x.toFixed(2) }},
      {{ selectedMap.origin_y.toFixed(2) }}
    </div>
    <button
      class="btn small"
      :disabled="!selectedMap || state.servicePending || state.status !== 'open'"
      @click="doSwitchMap"
    >
      切换地图
    </button>
    <p v-if="state.mapsError" class="tool-note warn-text">{{ state.mapsError }}</p>
    <p class="tool-note">切图以当前定位位姿作为初始位姿，执行前会二次确认。</p>
  </div>
</template>

<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import { pushLog, refreshMaps, state, switchMap } from '../../ros/app'

const selectedMapUuid = ref('')
const selectedMap = computed(() => state.maps.find((m) => m.uuid === selectedMapUuid.value) || null)

async function doRefreshMaps(): Promise<void> {
  await refreshMaps()
  if (!selectedMapUuid.value) {
    const cur = state.maps.find((m) => m.current)
    if (cur) selectedMapUuid.value = cur.uuid
  }
}

async function doSwitchMap(): Promise<void> {
  const m = selectedMap.value
  if (!m) return
  const pose = state.slam.robot_pose
  const text = `切换地图到「${m.name}」(${m.uuid})？\n初始位姿 x=${pose.x.toFixed(2)} y=${pose.y.toFixed(2)} yaw=${(
    (pose.theta * 180) /
    Math.PI
  ).toFixed(1)}°`
  if (!window.confirm(text)) return
  try {
    await switchMap(m, pose.x, pose.y, pose.theta)
    pushLog('info', `已请求切换地图：${m.name}`)
    selectedMapUuid.value = m.uuid
    void refreshMaps()
  } catch {
    /* 已写入日志 */
  }
}

watch(
  () => state.status,
  (s) => {
    if (s === 'open') void doRefreshMaps()
  },
  { immediate: true },
)
</script>

<style scoped>
.warn-text {
  color: #fcd34d;
}
</style>
