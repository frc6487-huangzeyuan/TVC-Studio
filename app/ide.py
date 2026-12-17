"""Studio IDE: read only the selected project and save UTF-8 sources with conflict checks."""
import codecs
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, Field

from .compiler import ROOT, build_is_current, build_project, current_project, scan_project, save_state
from .firmware_sil import build_firmware_sil
from .simulation import Experiment


class Edit(BaseModel):
    file: str
    version: str
    content: str


class SaveRequest(BaseModel):
    project: str
    edits: list[Edit]


class CompileRequest(BaseModel):
    project: str
    versions: dict[str, str]
    changed: list[str]
    mode: Literal['quick', 'sil']
    run: Experiment | None = None


class FormatRequest(BaseModel):
    content: str = Field(max_length=2_000_000)


def selected(path):
    active = current_project()['project']
    if active['path'] != path:
        raise HTTPException(409, '当前工程已切换，请重新打开 IDE。')
    return Path(path)


def sources(root):
    result = {}
    for item in scan_project(root)['files']:
        name = item['path']
        path = root / name
        if path.name.lower() in {'networksecrets.h', 'webassets.h'}:
            continue
        if path.resolve() == path and not path.is_symlink():
            result[name] = path
    return result


def version(raw):
    return hashlib.sha256(raw).hexdigest()


def workspace(path):
    root = selected(path)
    files = {}
    for name, file in sources(root).items():
        raw = file.read_bytes()
        try:
            content = raw.decode('utf-8-sig')
        except UnicodeDecodeError:
            raise ValueError(f'{name} 不是 UTF-8 文件，请先转换编码。')
        files[name] = dict(version=version(raw), content=content.replace('\r\n','\n'),
                           eol='CRLF' if b'\r\n' in raw else 'LF')
    return {'files': files, 'uri': root.as_uri()}


def replaced(path, data):
    # 临时文件与目标同目录，替换时不会留下半个文件。
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as file:
        temp = Path(file.name)
        try:
            file.write(data)
            file.close()
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)


def save(body):
    root = selected(body.project)
    paths = sources(root)
    changes = {}
    for edit in body.edits:
        if edit.file not in paths or edit.file in changes:
            raise ValueError('请选择当前工程中的可编辑源文件。')
        raw = paths[edit.file].read_bytes()
        if version(raw) != edit.version:
            raise HTTPException(409, f'{edit.file} 已被外部修改，刷新后对比草稿与磁盘版本。')
        text = edit.content.replace('\r\n','\n')
        if b'\r\n' in raw:
            text = text.replace('\n','\r\n')
        updated = text.encode('utf-8-sig' if raw.startswith(codecs.BOM_UTF8) else 'utf-8')
        if len(updated) >= 2_000_000:
            raise ValueError(f'{edit.file} 超出单文件大小限制。')
        changes[edit.file] = (raw, updated)
    written = []
    try:
        for name, (raw, updated) in changes.items():
            if paths[name].read_bytes() != raw:
                raise HTTPException(409, f'{name} 已变更，请刷新。')
            replaced(paths[name], updated)
            written.append(name)
        project = scan_project(root)
        state = current_project()
        save_state({'project':project,'build':state.get('build')})
    except Exception:
        for name in reversed(written):
            raw, updated = changes[name]
            if paths[name].read_bytes() == updated:
                replaced(paths[name], raw)
        raise
    return dict(versions={name:version(pair[1]) for name,pair in changes.items()}, project=project)


def format_source(text):
    binary = shutil.which('astyle') or r'C:\msys64\ucrt64\bin\astyle.exe'
    if not Path(binary).is_file():
        raise ValueError('未找到 AStyle。')
    result = subprocess.run([binary, '--mode=c'], input=text, capture_output=True, text=True,
                            encoding='utf-8', timeout=15, creationflags=subprocess.CREATE_NO_WINDOW)
    if result.returncode or (text.strip() and not result.stdout.strip()):
        raise ValueError(result.stderr or '格式化失败。')
    return {'content':result.stdout}


def check_workspace(body):
    files = sources(selected(body.project))
    if files.keys() != body.versions.keys():
        raise HTTPException(409, '工程文件列表已变更，请刷新。')
    for name, file in files.items():
        if version(file.read_bytes()) != body.versions[name]:
            raise HTTPException(409, f'{name} 已在磁盘上变更，请刷新。')


def compile_source(body):
    check_workspace(body)
    state = current_project()
    state['project'] = scan_project(body.project)
    build = state.get('build')
    mode = 'tvc-sil' if body.mode == 'sil' else state['project']['adapter']
    reused = bool(build and build['adapter']==mode and build['project_path']==body.project
                  and build_is_current(build))
    if not reused:
        compile_fn = build_firmware_sil if body.mode=='sil' else build_project
        state = compile_fn(body.project, persist=False)
        build = state['build']
    check_workspace(body)
    if not build_is_current(build):
        raise ValueError('编译期间源文件发生变化，请重新编译。')
    included = {entry['file'] for entry in build['files']}
    if build['adapter']=='tvc':
        included.discard('sim_controller.cpp')
    if body.mode=='quick':
        included.discard('sim_api.h')
    missing = sorted(set(body.changed)-included)
    if missing:
        raise ValueError('以下改动未参与本次编译，已取消运行：'+'、'.join(missing)+
                         ('。请使用完整 SIL 或检查工程入口。' if body.mode=='quick' else '。请检查 SIL 编译范围。'))
    return state, reused


def snapshot(project, build_id):
    root = selected(project)
    if not re.fullmatch(r'[0-9A-Za-z-]+', build_id):
        raise ValueError('无效的快照编号。')
    folder = ROOT / 'work/controllers' / build_id
    manifest = json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    if manifest['project_path'] != str(root):
        raise ValueError('快照来自其他工程。')
    included = {item['file'] for item in manifest['files']}
    if manifest['adapter']=='tvc':
        included.discard('sim_controller.cpp')
    return {name:(folder/'source'/name).read_text(encoding='utf-8-sig')
            for name in sources(root) if name in included and name!='sim_api.h'}
