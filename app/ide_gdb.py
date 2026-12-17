"""Loaded by the bundled GDB Python interpreter, not the Studio interpreter."""
import json
import os
import sys
import gdb


def report(payload):
    gdb.write('STUDIO_GDB '+json.dumps(payload)+'\n')
    gdb.flush()


def inspect_frame():
    frame=gdb.selected_frame()
    stack=[]
    while frame and len(stack)<12:
        location=frame.find_sal()
        if not location.symtab:
            break
        path=os.path.relpath(location.symtab.fullname(),os.path.join(folder,'source')).replace('\\','/')
        if path.startswith('../'):
            break
        stack.append({'file':path,'line':location.line,'name':frame.name()})
        frame=frame.older()
    values={}
    for expression in settings['watches']:
        try:
            values[expression]=str(gdb.parse_and_eval(expression))[:400]
        except gdb.error:
            values[expression]='—'
    report({'stack':stack,'watches':values,
            'locals':gdb.execute('info args',to_string=True)+gdb.execute('info locals',to_string=True)})


folder=os.environ['STUDIO_DEBUG_DIR']
with open(os.path.join(folder,'debug.json'),encoding='utf-8') as stream:
    settings=json.load(stream)
for setting in ['pagination off','confirm off','breakpoint pending on','print elements 12',
                'print repeats 4','auto-load off','print thread-events off']:
    gdb.execute('set '+setting)
class SourceBreakpoint(gdb.Breakpoint):
    def __init__(self,item):
        super().__init__(source=item['file'],line=item['line'])
        self.user_condition=item['condition']

    def stop(self):
        if not self.user_condition:
            return True
        try:
            return bool(gdb.parse_and_eval(self.user_condition))
        except gdb.error as exc:
            report({'error':'断点条件无效：'+str(exc)})
            return True


points=[SourceBreakpoint(item) for item in settings['breaks']]
command='run'
while True:
    try:
        gdb.execute(command)
    except gdb.error as exc:
        report({'error':str(exc)})
        break
    if not gdb.selected_inferior().pid:
        break
    inspect_frame()
    command=sys.stdin.readline().strip()
    if command=='runout':
        gdb.execute('disable breakpoints')
        command='continue'
    if command not in ('continue','step','next','finish'):
        break
