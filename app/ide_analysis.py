"""Local, read-only analysis of the editor's current source snapshot."""
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from pydantic import BaseModel
from . import ide
from .compiler import ROOT


class AnalysisRequest(BaseModel):
    project: str
    files: dict[str, str]


def analyze(body):
    root = ide.selected(body.project)
    allowed = ide.sources(root)
    if set(body.files) != set(allowed):
        raise ValueError('工程文件列表已变化，请先刷新 IDE。')
    binary = ROOT/'runtime/cppcheck/PFiles/Cppcheck/cppcheck.exe'
    executable = str(binary) if binary.is_file() else shutil.which('cppcheck')
    if not executable:
        raise ValueError('未找到 Cppcheck，请检查 Studio 的 runtime/cppcheck 目录。')
    dependencies = []
    for name, text in body.files.items():
        for match in re.finditer(r'^[ \t]*#[ \t]*include[ \t]*([<"])([^>"\r\n]+)[>"]', text, re.M):
            include = match.group(2).replace('\\', '/')
            relative = str(PurePosixPath(name).parent / include)
            target = next((p for p in (relative, include) if p in body.files), None)
            dependencies.append(dict(file=name, line=text.count('\n', 0, match.start())+1,
                                     include=include, target=target,
                                     kind='工程内' if target else '外部或未解析'))
    with tempfile.TemporaryDirectory(prefix='tvc-analysis-') as temporary:
        folder = Path(temporary)
        for name, text in body.files.items():
            path = folder / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding='utf-8')
        # Each sketch is checked independently; Arduino preprocessing is not reproduced.
        units = [name for name in body.files if Path(name).suffix.lower() in ('.ino', '.cpp', '.c', '.cc')]
        if not units:
            units = [name for name in body.files if Path(name).suffix.lower() in ('.h', '.hpp')]
        if not units:
            raise ValueError('工程中没有可分析的 C/C++ 或 Arduino 源文件。')
        command = [executable, '--xml', '--xml-version=2', '--enable=warning,performance,portability',
                   '--language=c++', '--std=c++17', '-I'+str(folder), '--suppress=missingIncludeSystem']
        versions = sorted((ROOT/'runtime/arduino-data/packages/esp32/hardware/esp32').glob('3.*'))
        if versions:
            command.append('-DESP_ARDUINO_VERSION_MAJOR=3')
        command += [str(folder/name) for name in units]
        result = subprocess.run(command, cwd=folder, capture_output=True, timeout=120,
                                creationflags=subprocess.CREATE_NO_WINDOW)
        try:
            report = ET.fromstring(result.stderr.decode('utf-8', errors='replace'))
        except ET.ParseError:
            raise ValueError('Cppcheck 执行失败：'+result.stderr.decode('utf-8', errors='replace')[:500])
        findings = []
        for error in report.findall('./errors/error'):
            location = error.find('location')
            if location is None:
                continue
            try:
                name = Path(location.get('file', '')).relative_to(folder).as_posix()
            except ValueError:
                continue
            if name in body.files:
                findings.append(dict(file=name, line=int(location.get('line', '1')), column=int(location.get('column', '1')),
                                     severity=error.get('severity'), id=error.get('id'), message=error.get('msg')))
        return dict(dependencies=dependencies, findings=findings, files=len(body.files), units=len(units),
                    version=report.find('cppcheck').get('version'))
