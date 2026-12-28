<template>
  <div class="tool-body">
    <div class="tool-grid2">
      <button class="btn" :disabled="busy" @click="doMode(1)">切到定位</button>
      <button class="btn" :disabled="busy" @click="doMode(0)">切到建图</button>
      <button class="btn warn" :disabled="busy" @click="doStopMap">结束建图</button>
      <button class="btn" :disabled="busy" @click="doDump">dump recorder</button>
    </div>
    <p class="tool-note">建图模式会重建地图；结束建图会保存当前地图。都会二次确认。</p>
    <div v-if="state.lastService" class="tool-box service-result" :title="state.lastService">
      {{ state.lastService }}
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { dumpRecorder, state, stopMapOperation, switchSlamMode } from '../../ros/app'

const busy = computed(() => state.servicePending || state.status !== 'open')

async function doMode(mode: 0 | 1): Promise<void> {
  const text = mode === 1 ? '切换到定位模式？' : '切换到建图模式？（会开始新的建图）'
  if (!window.confirm(text)) return
  try {
    await switchSlamMode(mode)
  } catch {
    /* 已写入日志 */
  }
}

async function doStopMap(): Promise<void> {
  const name = state.slam.map_name || 'map'
  if (!window.confirm(`结束建图并保存为「${name}」？`)) return
  try {
    await stopMapOperation(name)
  } catch {
    /* 已写入日志 */
  }
}

async function doDump(): Promise<void> {
  try {
    await dumpRecorder()
  } catch {
    /* 已写入日志 */
  }
}
</script>

<style scoped>
.service-result {
  font-size: 10px;
  color: #9fb4c7;
  word-break: break-all;
  max-height: 54px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
</style>
