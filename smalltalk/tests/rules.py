import sys,traceback,types,time,contextlib
class raises:
    def __init__(s,e): s.e=e
    def __enter__(s): return s
    def __exit__(s,t,v,b): assert t and issubclass(t,s.e); return True
pt=types.ModuleType("pytest"); pt.raises=raises; sys.modules["pytest"]=pt
import smallboard as sb
sys.path.insert(0,sb.C+"/tests")
sb.sim.SimCrawler.start_board=sb.start_board
import test_firmware as t
bad=0; names=[n for n in dir(t) if n.startswith("test_")]
for n in names:
    b=time.time()
    try: getattr(t,n)(); r="passed"
    except Exception: bad+=1; r="FAILED\n"+traceback.format_exc().strip()[-260:]
    print(n,r,f"{time.time()-b:.1f} s",flush=True)
    for v in sb.Board.vms: v.close()
    sb.Board.vms.clear()
print(len(names),"tests",bad,"failed")
sys.exit(bad != 0)
