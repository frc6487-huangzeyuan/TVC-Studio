"""启动本地仿真服务，并在桌面应用窗口中打开界面。"""
import multiprocessing,os,subprocess,sys,threading,time,urllib.request,webbrowser
from pathlib import Path
ROOT=Path(__file__).resolve().parent

def launch_log(message):
    with (ROOT/'reports/studio-launch.log').open('a',encoding='utf-8') as log:
        log.write(f'{time.strftime("%Y-%m-%d %H:%M:%S")} {message}\n')

def engine_listening():
    import socket
    with socket.socket() as sock:
        sock.settimeout(.5)
        return sock.connect_ex(('127.0.0.1',18768))==0

def serve_launcher():
    from http.server import BaseHTTPRequestHandler,HTTPServer
    import errno
    origin='http://127.0.0.1:18768'

    class Launcher(BaseHTTPRequestHandler):
        timeout=3

        def do_POST(self):
            if (self.path!='/start' or self.headers.get('Origin')!=origin
                    or self.headers.get('Host')!='127.0.0.1:18770'):
                self.send_error(403)
                return
            status=200
            child=self.server.child
            if not engine_listening() and (child is None or child.poll() is not None):
                try:
                    self.server.child=subprocess.Popen([sys.executable,str(ROOT/'run_studio.py'),'--no-browser'],
                                     cwd=ROOT,creationflags=subprocess.CREATE_NO_WINDOW)
                except OSError as exc:
                    launch_log(f'网页启动失败: {exc!r}')
                    status=500
            self.send_response(status)
            self.send_header('Access-Control-Allow-Origin',origin)
            self.end_headers()

    class LocalServer(HTTPServer):
        allow_reuse_address=False
        child=None

    try:
        server=LocalServer(('127.0.0.1',18770),Launcher)
    except OSError as exc:
        if exc.errno!=errno.EADDRINUSE and exc.winerror!=10048:
            launch_log(f'网页启动服务不可用: {exc!r}')
        return
    with server:
        while True:
            server.handle_request()

def open_tauri_window():
    executable=Path(os.environ.get('TVC_TAURI_EXE',ROOT/'runtime/tauri/TVC Studio Tauri.exe'))
    if not executable.is_file():
        raise FileNotFoundError(f'找不到 Tauri 工作台：{executable}')
    launch_log(f'启动 Tauri 窗口: {executable}')
    proc=subprocess.Popen([str(executable)],cwd=ROOT,creationflags=0x08000000,
        stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    launch_log(f'Tauri 窗口启动进程 PID={proc.pid}')

def open_window():
    url='http://127.0.0.1:18768'
    for _ in range(80):
        try:
            with urllib.request.urlopen(url+'/api/bootstrap',timeout=1) as r:
                if r.status==200:break
        except Exception:time.sleep(.2)
    mode=os.environ.get('TVC_WINDOW_MODE','tauri').strip().lower()
    if mode!='chromium':
        open_tauri_window()
        return
    # 显式回滚模式仍复用 Chromium 资料目录，并绕过旧入口 HTML 缓存。
    index=ROOT/'frontend/dist/index.html'
    if index.is_file():
        url+=f'/?build={index.stat().st_mtime_ns}'
    browser=next((p for p in [Path(r'C:\Program Files\Google\Chrome\Application\chrome.exe'),
        Path(r'C:\Program Files (x86)\Google\Chrome\Application\chrome.exe'),
        Path.home()/'AppData/Local/Google/Chrome/Application/chrome.exe',
        ROOT/'runtime/chromium/chrome-win/chrome.exe'] if p.is_file()),None)
    if browser:
        launch_log(f'启动窗口: {browser}')
        powershell=Path(os.environ['SystemRoot'])/'System32/WindowsPowerShell/v1.0/powershell.exe'
        proc=subprocess.Popen([str(powershell),'-NoProfile','-NonInteractive','-WindowStyle','Hidden',
            '-File',str(ROOT/'tools/open-studio-window.ps1'),str(browser),url,str(ROOT/'work/chrome-profile')],
            creationflags=0x08000000,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        launch_log(f'窗口启动进程 PID={proc.pid}')
        if sys.platform=='win32':
            subprocess.Popen([sys.executable,str(ROOT/'tools/window_icon.py'),str(browser)],creationflags=0x08000000)
    else:webbrowser.open(url)

if __name__=='__main__':
    multiprocessing.freeze_support();os.chdir(ROOT)
    if sys.stdout is None or sys.stderr is None:
        log=(ROOT/'reports/studio-server.log').open('a',encoding='utf-8',buffering=1)
        sys.stdout=log;sys.stderr=log
    if '--launcher' in sys.argv:
        serve_launcher()
        sys.exit(0)
    launch_log(f'启动进程 PID={os.getpid()}')
    if sys.platform=='win32':
        try:
            subprocess.Popen([sys.executable,str(ROOT/'run_studio.py'),'--launcher'],
                             cwd=ROOT,creationflags=subprocess.CREATE_NO_WINDOW)
        except OSError as exc:
            launch_log(f'网页启动服务未启动: {exc!r}')
    try:
        with urllib.request.urlopen('http://127.0.0.1:18768/api/bootstrap',timeout=.5) as r:
            if r.status==200:
                if '--no-browser' not in sys.argv:open_window()
                sys.exit(0)
    except Exception as exc:launch_log(f'已有服务检测或窗口启动失败: {exc!r}')
    if '--no-browser' not in sys.argv:threading.Thread(target=open_window,daemon=True).start()
    import uvicorn
    from app.server import app
    server=uvicorn.Server(uvicorn.Config(app,host='127.0.0.1',port=18768,log_level='warning'))
    app.state.uvicorn_server=server
    server.run()
