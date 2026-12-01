import ast, json, shutil
from pathlib import Path
root=Path('/home/allin/Projects/offroad_rl')
source=root/'src/longitudinal_control/slope/pid_loop.py'
result_base=root/'results/longitudinal_control/slope/pid_loop'
before=set(result_base.iterdir())
tree=ast.parse(source.read_text())
# 只跳过窗口与人工回车；PID、话题、物理场景和数据保存均执行现有代码。
launches=0; guards=0
for node in ast.walk(tree):
    if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='gui' for t in node.targets) and isinstance(node.value,ast.Call):
        node.value=ast.Constant(None); launches+=1
    if isinstance(node,ast.If) and isinstance(node.test,ast.Compare) and isinstance(node.test.left,ast.Call):
        call=node.test.left
        if isinstance(call.func,ast.Attribute) and isinstance(call.func.value,ast.Name) and call.func.value.id=='gui' and call.func.attr=='poll':
            node.test=ast.BoolOp(op=ast.And(),values=[ast.Compare(left=ast.Name(id='gui',ctx=ast.Load()),ops=[ast.IsNot()],comparators=[ast.Constant(None)]),node.test]); guards+=1
assert launches==1 and guards==1,(launches,guards)
ast.fix_missing_locations(tree)
ns={'__file__':str(source),'__name__':'pid_tuning_check','input':lambda prompt:'',}
exec(compile(tree,str(source),'exec'),ns)
ns['main']()
created=set(result_base.iterdir())-before
assert len(created)==1,created
result=created.pop()
with (result/'run.log').open('a') as log:
    log.write('调参验证：使用原有 PID 代码及真实 Gazebo 物理仿真，跳过 GUI 和人工回车；未验证 GUI。\n')
shutil.copy2(__file__,result/'verification_harness.py')
print('VERIFIED_RESULT='+str(result),flush=True)
