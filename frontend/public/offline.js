// Only handle navigation to the studio. API responses and project data stay network-only.
self.addEventListener('fetch', event => {
  const request = event.request;
  const url = new URL(request.url);
  if (request.mode !== 'navigate' || request.method !== 'GET' ||
      url.origin !== self.location.origin || !['/', '/index.html'].includes(url.pathname)) return;
  event.respondWith(fetch(request).catch(() => new Response(offlinePage, {
    headers: {'Content-Type': 'text/html; charset=utf-8', 'Cache-Control': 'no-store'}
  })));
});

const offlinePage = `<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>TVC Studio · 后台离线</title>
<style>
  :root {color-scheme:light dark;font:15px system-ui,"Microsoft YaHei",sans-serif}
  body {margin:0;display:grid;place-items:center;min-height:100vh;background:light-dark(#f4f6fa,#12161e)}
  main {text-align:center;padding:24px}
  h1 {font-size:24px;margin:0}
  p {opacity:.75;margin:12px 0 24px}
  button {font:inherit;cursor:pointer;border:0;border-radius:8px;padding:10px 24px;color:white;background:#315ed6}
  button:disabled {opacity:.65;cursor:wait}
</style>
<main><h1>TVC Studio</h1><p role="status">本地后台已离线</p><button>启动后台</button></main>
<script>
  const button = document.querySelector('button');
  const message = document.querySelector('p');
  button.onclick = async () => {
    button.disabled = true;
    message.textContent = '正在启动后台…';
    try {
      const result = await fetch('http://127.0.0.1:18770/start', {method:'POST', signal:AbortSignal.timeout(4000)});
      if (!result.ok) throw new Error();
    } catch {
      message.textContent = '本地启动服务不可用，请双击 TVC Studio.exe';
      button.disabled = false;
      return;
    }
    setTimeout(() => {
      button.disabled = false;
      message.textContent = '连接超时，请重试或双击 TVC Studio.exe';
    }, 15000);
  };
  async function reconnect() {
    try {
      const response = await fetch('/api/tuning/state', {cache:'no-store'});
      if (response.ok) return location.reload();
    } catch {}
    setTimeout(reconnect, 2000);
  }
  reconnect();
</script></html>`;
