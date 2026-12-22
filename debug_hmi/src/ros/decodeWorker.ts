// 大点云/栅格解码 Worker：避免在主线程做 zlib 解压 + 逐点坐标还原。
import { decodeCloud, decodeGrid } from './frameDecode'

self.onmessage = async (ev: MessageEvent) => {
  const { id, kind, frame } = ev.data || {}
  try {
    if (kind === 'grid') {
      const data = await decodeGrid(frame)
      ;(self as any).postMessage({ id, ok: true, data }, [data.data.buffer])
    } else {
      const data = await decodeCloud(frame)
      const transfer: Transferable[] = [data.positions.buffer]
      if (data.colors) transfer.push(data.colors.buffer)
      if (data.intensity) transfer.push(data.intensity.buffer)
      ;(self as any).postMessage({ id, ok: true, data }, transfer)
    }
  } catch (e) {
    ;(self as any).postMessage({ id, ok: false, error: e instanceof Error ? e.message : String(e) })
  }
}
