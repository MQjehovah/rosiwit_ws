/**
 * 隧道 token 自动续期：隧道地址里的 ?token=... 是短期凭证（默认 30 分钟）。
 * 客户端在过期前调用 /api/tunnel-ticket/refresh 换一个新 token，连接断开重连
 * 时就会用新 token，而不是在半小时后失效。
 */

function decodeExp(token: string): number | null {
  try {
    const payload = token.split('.')[0]
    const padded = payload.replace(/-/g, '+').replace(/_/g, '/') + '='.repeat((4 - (payload.length % 4)) % 4)
    const json = JSON.parse(atob(padded))
    return typeof json.exp === 'number' ? json.exp : null
  } catch {
    return null
  }
}

/**
 * 给隧道 URL 启动自动续期。返回 stop 函数。
 * onToken 会在拿到新 token 后回调新的完整 URL（token 已替换）。
 */
export function startTunnelTokenRefresh(rawUrl: string, onToken: (newUrl: string) => void): () => void {
  let current: URL
  try {
    current = new URL(rawUrl)
  } catch {
    return () => {}
  }
  const idx = current.pathname.indexOf('/tunnel/')
  if (idx < 0) return () => {}
  let token = current.searchParams.get('token') || ''
  if (!token) return () => {}

  const basePath = current.pathname.slice(0, idx)
  const httpProto = current.protocol === 'wss:' ? 'https:' : 'http:'
  const refreshURL = `${httpProto}//${current.host}${basePath}/api/tunnel-ticket/refresh`

  let stopped = false
  let timer: ReturnType<typeof setTimeout> | null = null

  const schedule = (expSec: number | null): void => {
    if (stopped) return
    const remaining = expSec ? expSec - Date.now() / 1000 : 20 * 60
    const effective = remaining > 0 ? remaining : 1
    // 续期时间：过期前 5 分钟（短 TTL 时按 1/3 余量）。
    const margin = Math.min(300, Math.max(30, effective / 3))
    const delayMs = Math.max(1000, (effective - margin) * 1000)
    timer = setTimeout(() => void refresh(), delayMs)
  }

  const refresh = async (): Promise<void> => {
    if (stopped) return
    try {
      const res = await fetch(refreshURL, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ token }),
      })
      if (!res.ok) {
        // 401/404 表示 token 已失效或服务端未启用鉴权，继续重试没有意义。
        if (res.status === 401 || res.status === 404) return
        throw new Error(`HTTP ${res.status}`)
      }
      const data = await res.json()
      if (!data?.token) throw new Error('missing token')
      token = data.token
      current.searchParams.set('token', token)
      onToken(current.toString())
      schedule(typeof data.expires_at === 'number' ? data.expires_at : decodeExp(token))
    } catch {
      if (!stopped) timer = setTimeout(() => void refresh(), 60_000)
    }
  }

  schedule(decodeExp(token))
  return () => {
    stopped = true
    if (timer) clearTimeout(timer)
    timer = null
  }
}
