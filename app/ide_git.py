"""Git operations for the project selected in Studio, never for the Studio repository."""
from pathlib import Path
import os
import subprocess
from pydantic import BaseModel
from .ide import selected


class GitRequest(BaseModel):
    project: str
    file: str = ''
    staged: bool = False
    message: str = ''


def run(root, *args, ok=(0,)):
    env = os.environ.copy()
    env['GIT_TERMINAL_PROMPT'] = '0'
    result = subprocess.run(['git', '-C', str(root), '--literal-pathspecs', *args], capture_output=True,
                            timeout=30, env=env, creationflags=subprocess.CREATE_NO_WINDOW)
    if result.returncode not in ok:
        raise ValueError(result.stderr.decode('utf-8', errors='replace').strip() or 'Git 操作失败。')
    return result.stdout.decode('utf-8', errors='replace')


def repository(project):
    root = selected(project).resolve()
    repo = Path(run(root, 'rev-parse', '--show-toplevel').strip()).resolve()
    return root, repo


def pathspec(project, name):
    root, repo = repository(project)
    relative = Path(name)
    if not name or relative.is_absolute() or '..' in relative.parts:
        raise ValueError('请选择当前工程内的文件。')
    file = root / relative
    if not file.resolve().is_relative_to(root):
        raise ValueError('文件不在当前工程内。')
    return root, repo, file.relative_to(repo).as_posix()


def status(body):
    root, repo = repository(body.project)
    prefix = root.relative_to(repo).as_posix()
    spec = '.' if prefix == '.' else prefix
    raw = run(repo, 'status', '--porcelain=v1', '-z', '--no-renames', '--untracked-files=all', '--', spec)
    changes = []
    for row in raw.split('\0'):
        if not row:
            continue
        code, name = row[:2], row[3:]
        try:
            name = (repo/name).relative_to(root).as_posix()
        except ValueError:
            continue
        changes.append(dict(file=name, index=code[0], worktree=code[1], untracked=code=='??'))
    branch = run(repo, 'branch', '--show-current').strip() or '(detached HEAD)'
    return dict(root=str(repo), branch=branch, changes=changes)


def diff(body):
    root, repo, name = pathspec(body.project, body.file)
    if not body.staged and not run(repo, 'ls-files', '--', name).strip():
        path = root / body.file
        return {'diff': '未跟踪文件（磁盘内容）：\n'+path.read_text(encoding='utf-8', errors='replace') if path.is_file() else ''}
    args = ['diff', '--no-ext-diff', '--no-color']
    if body.staged:
        args.append('--cached')
    return {'diff': run(repo, *args, '--', name)}


def stage(body):
    _, repo, name = pathspec(body.project, body.file)
    run(repo, 'add', '-A', '--', name)
    return status(body)


def unstage(body):
    _, repo, name = pathspec(body.project, body.file)
    if run(repo, 'rev-parse', '--verify', 'HEAD', ok=(0, 128)).strip():
        run(repo, 'restore', '--staged', '--', name)
    else:
        run(repo, 'update-index', '--force-remove', '--', name)
    return status(body)


def commit(body):
    root, repo = repository(body.project)
    message = body.message.strip()
    if not message:
        raise ValueError('请输入提交说明。')
    # Git commits the entire index; prevent accidentally including staged files outside this project.
    staged = run(repo, 'diff', '--cached', '--name-only', '-z').split('\0')
    if any(p and not (repo/p).resolve().is_relative_to(root) for p in staged):
        raise ValueError('暂存区包含工程目录之外的文件，请在 Git 中检查后再提交。')
    if not any(staged):
        raise ValueError('暂存区为空。')
    output = run(repo, 'commit', '-m', message)
    return status(body) | {'output': output}
