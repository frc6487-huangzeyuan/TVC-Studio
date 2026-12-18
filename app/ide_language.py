"""Per-editor clangd session, scoped to the files from the active project."""
import asyncio
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
from urllib.parse import unquote

from .compiler import ROOT, GXX, current_project
from .ide import sources


def clangd_binary():
    candidates = [
        ROOT/'runtime/clangd/bin/clangd.exe',
        shutil.which('clangd'),
        *sorted(Path(r'D:\Code\Arduino-VSCode-Tools\clangd').glob('*/bin/clangd.exe'), reverse=True),
        Path(os.environ.get('LOCALAPPDATA',''))/'Programs/Arduino IDE/resources/app/lib/backend/resources/clangd.exe'
    ]
    return next((str(path) for path in candidates if path and Path(path).is_file()), None)


def clang_flags(root):
    # 使用本机仿真编译器的标准库。Arduino 目标的编译错误仍以实际构建输出为准。
    include=GXX.parent.parent/'include'
    flags=['-xc++','-std=c++17','--target=x86_64-w64-windows-gnu',
           '-I'+str(root),'-I'+str(ROOT/'controllers'),'-I'+str(ROOT/'controllers/firmware_sil'),
           '-I'+str(ROOT/'runtime/arduino-user/libraries/ArduinoJson/src')]
    versions=sorted((include/'c++').glob('*'),reverse=True)
    if versions:
        cpp=versions[0]
        for directory in [cpp,cpp/'x86_64-w64-mingw32',cpp/'backward',include]:
            flags.extend(['-isystem',str(directory)])
    return flags


def sketch_text(text):
    # Arduino 为先调用后定义的函数补充前置声明。放在已有空行，保持诊断行号不变。
    signatures=re.compile(r'^((?:static\s+)?(?:void|bool|int|float|double|u?int\d+_t)\s+(\w+)\s*\([^()\n;=]*\))\s*\{',re.M)
    declarations=[]
    for match in signatures.finditer(text):
        before=text[:match.start()]
        name=match.group(2)
        if re.search(r'\b'+name+r'\s*\(',before) and match.group(1)+';' not in before:
            declarations.append(match.group(1)+';')
    if not declarations:
        return text
    gap=re.search(r'(?m)^#include[^\n]*\n(?=\n)',text)
    if not gap:
        return text
    return text[:gap.end()]+' '.join(declarations)+text[gap.end():]


def read_message(stream):
    size = 0
    while True:
        line = stream.readline()
        if not line:
            return None
        if line.strip()==b'':
            break
        if line.lower().startswith(b'content-length:'):
            size = int(line.split(b':')[1])
    return json.loads(stream.read(size))


async def session(ws):
    await ws.accept()
    root = Path(current_project()['project']['path'])
    allowed = {unquote(path.as_uri()).lower() for path in sources(root).values()}
    binary = clangd_binary()
    if not binary:
        await ws.close(code=1011)
        return
    command = [binary, '--background-index=false', '--enable-config=false', '--clang-tidy=false',
               '--header-insertion=never', '--log=error', '-j=2', '--query-driver='+str(GXX)]
    child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             cwd=root, creationflags=subprocess.CREATE_NO_WINDOW)

    def send(message):
        data = json.dumps(message,ensure_ascii=False).encode()
        child.stdin.write(f'Content-Length: {len(data)}\r\n\r\n'.encode()+data)
        child.stdin.flush()

    async def from_editor():
        valid = {'didOpen','didClose','didChange','completion','definition','hover','documentSymbol','codeAction'}
        while True:
            msg = await ws.receive_json()
            method = msg['method']
            if method=='initialize':
                msg['params'] = {'processId':os.getpid(), 'rootUri':root.as_uri(),
                    'capabilities':{'textDocument':{
                        'hover':{'contentFormat':['markdown','plaintext']},
                        'codeAction':{'codeActionLiteralSupport':{
                            'codeActionKind':{'valueSet':['quickfix']}}},
                    }},
                    'initializationOptions':{'fallbackFlags':clang_flags(root), 'clangdFileStatus':False}}
            elif method=='$/cancelRequest':
                if not isinstance(msg.get('params',{}).get('id'),int):
                    continue
            elif method!='initialized':
                if method not in {'textDocument/'+kind for kind in valid}:
                    continue
                if unquote(msg['params']['textDocument']['uri']).lower() not in allowed:
                    continue
                if msg['params']['textDocument']['uri'].lower().endswith('.ino'):
                    if method=='textDocument/didOpen':
                        document=msg['params']['textDocument']
                        document['text']=sketch_text(document['text'])
                    if method=='textDocument/didChange':
                        for change in msg['params']['contentChanges']:
                            change['text']=sketch_text(change['text'])
            await asyncio.to_thread(send,msg)

    async def from_server():
        while True:
            msg = await asyncio.to_thread(read_message,child.stdout)
            if msg is None:
                return
            await ws.send_json(msg)

    tasks = [asyncio.create_task(fn()) for fn in (from_editor,from_server)]
    try:
        await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
    finally:
        for task in tasks:
            task.cancel()
        if child.poll() is None:
            child.terminate()
        await asyncio.to_thread(child.wait)
        await asyncio.gather(*tasks,return_exceptions=True)
        child.stdin.close()
        child.stdout.close()
