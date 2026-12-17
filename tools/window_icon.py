"""为 Chromium 工作台窗口设置 Windows 原生图标。"""
import ctypes as c
from ctypes import wintypes as w
import sys,time
from pathlib import Path

u=c.windll.user32
k=c.windll.kernel32
u.EnumWindows.argtypes=[c.WINFUNCTYPE(w.BOOL,w.HWND,w.LPARAM),w.LPARAM]
u.GetWindowTextW.argtypes=[w.HWND,w.LPWSTR,c.c_int]
u.GetWindowThreadProcessId.argtypes=[w.HWND,c.POINTER(w.DWORD)]
u.LoadImageW.argtypes=[w.HINSTANCE,w.LPCWSTR,w.UINT,c.c_int,c.c_int,w.UINT]
u.LoadImageW.restype=w.HANDLE
u.SendMessageW.argtypes=[w.HWND,w.UINT,w.WPARAM,w.LPARAM]
u.SendMessageW.restype=c.c_void_p
k.OpenProcess.argtypes=[w.DWORD,w.BOOL,w.DWORD]
k.OpenProcess.restype=w.HANDLE
k.QueryFullProcessImageNameW.argtypes=[w.HANDLE,w.DWORD,w.LPWSTR,c.POINTER(w.DWORD)]
k.CloseHandle.argtypes=[w.HANDLE]
k.WaitForSingleObject.argtypes=[w.HANDLE,w.DWORD]
root=Path(__file__).resolve().parents[1]
icon_path=root/'frontend/dist/tvc-studio.ico'
browser_path=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else (root/'runtime/chromium/chrome-win/chrome.exe').resolve()
callback_type=c.WINFUNCTYPE(w.BOOL,w.HWND,w.LPARAM)

def find_window():
    found=[]
    @callback_type
    def visit(hwnd,_):
        title=c.create_unicode_buffer(256)
        u.GetWindowTextW(hwnd,title,256)
        if not title.value.startswith('TVC Studio'):return True
        pid=w.DWORD();u.GetWindowThreadProcessId(hwnd,c.byref(pid))
        proc=k.OpenProcess(0x1000,False,pid.value)
        if proc:
            name=c.create_unicode_buffer(32768);size=w.DWORD(len(name))
            if k.QueryFullProcessImageNameW(proc,0,name,c.byref(size)) and Path(name.value).resolve()==browser_path:
                found.append((hwnd,pid.value))
            k.CloseHandle(proc)
        return True
    u.EnumWindows(visit,0)
    return found

def main():
    if not icon_path.is_file():return
    windows=[]
    for _ in range(100):
        windows=find_window()
        if windows:break
        time.sleep(.2)
    if not windows:return
    icons=[u.LoadImageW(None,str(icon_path),1,n,n,0x10) for n in (24,48)]
    if not all(icons):return
    # 页面加载时 Chromium 可能重新设置窗口图标，启动阶段短暂重设。
    for delay in (0,1,3,5):
        time.sleep(delay)
        for hwnd,_ in windows:
            if u.IsWindow(hwnd):
                u.SendMessageW(hwnd,0x80,0,icons[0])
                u.SendMessageW(hwnd,0x80,1,icons[1])
    # 保持图标句柄有效，直至对应 Chromium 进程结束。
    proc=k.OpenProcess(0x100000,False,windows[0][1])
    if proc:
        k.WaitForSingleObject(proc,0xffffffff);k.CloseHandle(proc)

if __name__=='__main__':main()
