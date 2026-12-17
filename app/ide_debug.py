"""Debug a separate, symbol-enabled simulation build without replacing the active controller."""
import asyncio
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from fastapi import HTTPException, WebSocketDisconnect
from pydantic import BaseModel, Field

from .compiler import GXX, ROOT, build_project
from .ide import CompileRequest, check_workspace


class Breakpoint(BaseModel):
    file: str
    line: int = Field(ge=1)
    condition: str = ''


class DebugRequest(CompileRequest):
    breaks: list[Breakpoint] = Field(min_length=1, max_length=32)
    watches: list[str] = Field(max_length=30)


def prepare(body):
    check_workspace(body)
    if body.mode!='quick' or not body.run:
        raise ValueError('源代码调试需要算法级仿真或 C++ 接口。')
    result=build_project(body.project,persist=False,debug=True)
    check_workspace(body)
    build=result['build']
    included={entry['file'] for entry in build['files']}
    for point in body.breaks:
        if point.file not in included or point.file not in body.versions:
            raise ValueError(f'{point.file} 未参与本次仿真编译。')
    for value in body.watches+[point.condition for point in body.breaks]:
        if len(value)>150 or not re.fullmatch(r'[\w.\[\]<>!= +*/&|-]*',value) or re.search(r'(?<![!<>=])=(?!=)|\+\+|--',value):
            raise ValueError('请使用变量名、数组下标、成员访问或简单比较表达式。')
    if set(body.changed)-included:
        raise ValueError('部分修改未参与调试编译，请检查编译范围。')
    folder=Path(build['dll']).parent
    data={'breaks':[point.model_dump() for point in body.breaks],'watches':body.watches,
          'config':body.run.model_dump()|{'realtime':False}}
    (folder/'debug.json').write_text(json.dumps(data),encoding='utf-8')
    return folder


async def session(ws):
    await ws.accept()
    child=None
    try:
        body=DebugRequest(**await ws.receive_json())
        gdb=GXX.with_name('gdb.exe')
        if not gdb.is_file():
            raise ValueError('未找到 GDB。')
        folder=await asyncio.to_thread(prepare,body)
        python=Path(sys.executable).with_name('python.exe')
        env=os.environ.copy()
        env['STUDIO_DEBUG_DIR']=str(folder)
        env['PYTHONIOENCODING']='utf-8'
        child=subprocess.Popen([str(gdb),'-nx','-q','--batch','-ex','source app/ide_gdb.py',
                                '--args',str(python),'-s','-m','app.ide_debug'],
                               cwd=ROOT,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)

        async def read_debugger():
            tail=[]
            while line:=await asyncio.to_thread(child.stdout.readline):
                text=line.decode('utf-8',errors='replace').strip()
                if text.startswith('STUDIO_GDB '):
                    await ws.send_json(json.loads(text[11:]))
                elif text:
                    tail=(tail+[text])[-8:]
            if child.wait()!=0:
                raise ValueError('\n'.join(tail))
            result=folder/'result.json'
            if result.exists():
                await ws.send_json(json.loads(result.read_text(encoding='utf-8')))
            else:
                raise ValueError('调试运行提前结束。'+'\n'.join(tail))

        async def control():
            while True:
                command=await ws.receive_text()
                if command not in ('continue','next','step','finish','runout'):
                    return
                child.stdin.write((command+'\n').encode())
                child.stdin.flush()

        tasks=[asyncio.create_task(fn()) for fn in (control,read_debugger)]
        done,pending=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
        for task in pending:
            task.cancel()
        for task in done:
            task.result()
    except WebSocketDisconnect:
        return
    except (HTTPException,ValueError,OSError,KeyError,RuntimeError) as exc:
        await ws.send_json({'error':str(exc)})
    finally:
        if child:
            if child.poll() is None:
                child.terminate()
            await asyncio.to_thread(child.wait)
            child.stdin.close()
            child.stdout.close()
    await ws.close()


if __name__=='__main__':
    import queue
    from .simulation import run_experiment
    folder=Path(os.environ['STUDIO_DEBUG_DIR'])
    settings=json.loads((folder/'debug.json').read_text(encoding='utf-8'))
    build=json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    packets=queue.Queue()
    run_experiment(settings['config'],build,'debug',packets,queue.Queue(),record=False)
    final=packets.queue[-1]
    (folder/'result.json').write_text(json.dumps({'finished':final['message']}),encoding='utf-8')
