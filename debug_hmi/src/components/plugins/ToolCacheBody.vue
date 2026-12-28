<template>
  <div class="tool-body">
    <div class="tool-meta">{{ cacheMeta || '诊断' }}</div>
    <p class="tool-note">{{ cacheText }}</p>
    <div class="tool-row">
      <button class="btn small" @click="refreshCacheInfo">刷新占用</button>
      <button class="btn small" @click="doClearGridCache">清栅格缓存</button>
      <button class="btn small" @click="doClearMapCache">清本地地图缓存</button>
      <button class="btn small" @click="doClearFrameCache">清显示项缓存</button>
    </div>
  </div>
</template>

<script setup lang="ts">
import { onMounted, ref } from 'vue'
import { pushLog } from '../../ros/app'
import { clearAllDisplayMapCache } from '../../ros/mapCache'
import { clearGridCache } from '../../ros/gridCache'
import { clearAllDisplayFrameCache } from '../../ros/topicCache'

const cacheMeta = ref('')
const cacheText = ref(
  '显示项缓存默认关闭；开启“缓存”后前端在本机 IndexedDB 保存最后一帧，桥端也保留最后一条消息，重启 HMI 可直接恢复。',
)

async function refreshCacheInfo(): Promise<void> {
  const parts: string[] = []
  try {
    if (navigator.storage?.estimate) {
      const est = await navigator.storage.estimate()
      const used = est.usage ?? 0
      const quota = est.quota ?? 0
      parts.push(`站点存储 ${(used / 1024 / 1024).toFixed(1)} MB / ${(quota / 1024 / 1024).toFixed(0)} MB`)
    }
  } catch {
    /* ignore */
  }
  try {
    parts.push(`localStorage ${(JSON.stringify(localStorage).length / 1024).toFixed(1)} KB`)
  } catch {
    /* ignore */
  }
  cacheText.value = parts.join(' · ') || '无法读取缓存占用'
  cacheMeta.value = parts[0] || '诊断'
}

async function doClearGridCache(): Promise<void> {
  try {
    await clearGridCache()
    pushLog('info', '已清理栅格缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理栅格缓存失败：${(e as Error).message}`)
  }
}

async function doClearFrameCache(): Promise<void> {
  if (!window.confirm('清理前端显示项缓存（IndexedDB 中保存的最后一帧点云/栅格）？')) return
  try {
    await clearAllDisplayFrameCache()
    pushLog('info', '已清理显示项缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理显示项缓存失败：${(e as Error).message}`)
  }
}

async function doClearMapCache(): Promise<void> {
  if (!window.confirm('清理所有本地 PCD/xzmap 的 IndexedDB 缓存？')) return
  try {
    await clearAllDisplayMapCache()
    pushLog('info', '已清理本地地图缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理地图缓存失败：${(e as Error).message}`)
  }
}

onMounted(() => {
  void refreshCacheInfo()
})
</script>
