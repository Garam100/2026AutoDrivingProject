p = '/home/leepl/shared_dir/claude_work/lattice_pp/myrun.py'
t = open(p).read()
old = '''def launch(tag, cmd):
    f = open(os.path.join(OUT, tag + '.log'), 'w')
    p = subprocess.Popen(cmd, cwd=WS, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)'''
new = '''def launch(tag, cmd, env=None):
    f = open(os.path.join(OUT, tag + '.log'), 'w')
    p = subprocess.Popen(cmd, cwd=WS, stdout=f, stderr=subprocess.STDOUT, start_new_session=True, env=env)'''
assert old in t; t = t.replace(old, new)
# the simulator launch also starts its own rviz every run; give that launch no display so its rviz
# exits at once, and keep one persistent rviz (rviz_keep.sh) open across runs instead
old = "        launch('base', ['ros2', 'launch', '/home/misys/shared_dir/pp_speed14_20261101/lowload/base_launch.xml',"
assert old in t
t = t.replace("summary = {'name': a.name,", "NODISP = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY')}\n"
              "subprocess.run(['bash', ROOT + '/rviz_keep.sh'])\nsummary = {'name': a.name,", 1)
open(p, 'w').write(t)
print('patched')
