import sys, time, importlib.util
spec = importlib.util.spec_from_file_location('dlp_scope_fixtures', 'dlp_scope_fixtures.py')
m = importlib.util.module_from_spec(spec); sys.modules['dlp_scope_fixtures']=m
spec.loader.exec_module(m)
t=time.time()
for tp in sys.argv[1:]:
    m.M(tp); print(tp,'done',round(time.time()-t,1),flush=True)
