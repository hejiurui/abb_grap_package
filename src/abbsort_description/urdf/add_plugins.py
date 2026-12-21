path = '/home/lian/abbsort_ws/src/abbsort_description/urdf/abbsort.urdf.xacro'
src = open(path).read()
if 'abbsort_plugins' not in src:
    src = src.replace('</robot>', '  <xacro:include filename=\
