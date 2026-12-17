"""隔离临时目录验证编译任务、下载与源码刷新；不调用真实编译器或设备。"""
import hashlib,json,sys,tempfile,threading,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from fastapi.testclient import TestClient
import app.firmware_build as fb
import app.server as server

def wait(builder):
    for _ in range(200):
        state=builder.status()
        if state['status']!='running':return state
        time.sleep(.01)
    raise AssertionError('mock build did not finish')

with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp);project=root/'Sketch';project.mkdir();(project/'Sketch.ino').write_text('void setup(){} void loop(){}')
    release=threading.Event();calls=[]
    def compile_mock(command,**kwargs):
        calls.append(command);assert command[1]=='compile' and 'upload' not in command
        assert release.wait(3)
        output=Path(command[command.index('--build-path')+1]);(output/'Sketch.ino.bin').write_bytes(b'fixture-firmware')
        kwargs['stdout'].write(b'Compile fixture passed\n');return SimpleNamespace(returncode=0)
    with patch.object(fb,'STATE',root/'state.json'),patch.object(fb,'BUILD_ROOT',root/'build'),patch.object(fb,'find_cli',return_value='fake-cli'):
        builder=fb.FirmwareBuilder()
        with patch.object(fb.subprocess,'run',side_effect=compile_mock):
            assert builder.start(str(project))['status']=='running'
            try:builder.start(str(project));raise AssertionError('duplicate build accepted')
            except ValueError:pass
            release.set();done=wait(builder)
        assert done['status']=='completed' and done['source_current'] and done['artifacts'][0]['name']=='Sketch.ino.bin',done
        assert 'Compile fixture passed' in done['log']
        with patch.object(server,'firmware_builder',builder):
            client=TestClient(server.app,base_url='http://127.0.0.1:8765')
            assert client.get('/api/firmware/build').json()['status']=='completed'
            assert client.get(f"/api/firmware/build/{done['id']}/Sketch.ino.bin").content==b'fixture-firmware'
            assert client.get(f"/api/firmware/build/{done['id']}/unknown.bin").status_code==400
            assert client.post('/api/firmware/build',json={'path':str(project)},headers={'origin':'http://example.com'}).status_code==403
            source=project/'sim_controller.cpp';source.write_text('old code')
            dll=root/'controller.dll';dll.write_bytes(b'fixture')
            build={'dll':str(dll),'adapter':'custom','project_path':str(project),'files':[{'file':'sim_controller.cpp','sha256':hashlib.sha256(source.read_bytes()).hexdigest()}]}
            old={'project':{'path':str(project)},'build':build}
            with patch.object(server,'current_project',return_value=old),patch.object(server,'save_state') as saved:
                assert client.post('/api/project/refresh',json={'path':str(project)}).json()['build_current']
                source.write_text('new code from disk')
                assert not client.post('/api/project/refresh',json={'path':str(project)}).json()['build_current']
                assert client.post('/api/project/source',json={'project':str(project),'file':'sim_controller.cpp'}).json()['content']=='new code from disk'
                assert saved.called
        assert not builder.status()['source_current']
        def changed(command,**kwargs):
            (project/'Sketch.ino').write_text('changed during compile');return compile_mock(command,**kwargs)
        with patch.object(fb.subprocess,'run',side_effect=changed):
            builder.start(str(project));failed=wait(builder)
        assert failed['status']=='error' and not failed['artifacts'] and '源码发生变化' in failed['message']
        with patch.object(fb.subprocess,'run',return_value=SimpleNamespace(returncode=1)):
            builder.start(str(project));assert wait(builder)['status']=='error'
        (project/'Sketch.ino').unlink()
        try:builder.start(str(project));raise AssertionError('missing sketch accepted')
        except ValueError:pass
print('PASS firmware jobs, duplicate guard, log/artifacts, source changes, failure, local origin and refresh invalidation (no hardware)')
