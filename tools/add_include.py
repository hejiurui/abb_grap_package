path = '/home/lian/abbsort_ws/src/abbsort_description/urdf/abbsort.urdf.xacro'
src = open(path).read()
include_line = '  <xacro:include filename="$(find abbsort_description)/urdf/abbsort_plugins.xacro"/>'
if 'abbsort_plugins' not in src:
    src = src.replace('</robot>', include_line + '\n</robot>')
    open(path, 'w').write(src)
    print('included')
else:
    print('already')
