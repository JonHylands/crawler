"""The MicroPython firmware and the Smalltalk one, side by side, with the same random input."""
#
# compare.py FIRST-SEED SEEDS STEPS. Not compared, since this one does it better on purpose: a
# packet right after junk, the rest of a broken packet, a command that has expired and then
# gets a longer timeout, and "paused" with null or 0, which only Python takes for false.
# Only this one says which range sensors have failed, at address 68, so the test fills that in for Python.
import sys,random,json,time
import smallboard as sb
from crawler.firmware import Firmware,SimClock
from crawler.bioloid import build_packet
from crawler import control_table as ct
class O: pass
def run(seed,steps):
    r=random.Random(seed); clock=SimClock(r.choice([0.0,(1<<30)/1000-3.0])); n=0; seen=set()
    enc,rcs,rct,imu=O(),O(),O(),O(); R=[O() for _ in range(4)]; ss,ms,ss2,ms2=O(),O(),O(),O()
    for q in(ss,ms,ss2,ms2): q.v=None; q.position=(lambda q:lambda v:setattr(q,"v",max(1000,min(2000,v))))(q)
    st=dict(e=0,s=0,t=0,ia=None,ang=(0,0,0),d=[None]*4,a=[None]*4)
    enc.value=lambda:st["e"]%(1<<31); rcs.signal=lambda:st["s"]; rct.signal=lambda:st["t"]
    imu.update=lambda:None; imu.age_ms=lambda:st["ia"]; imu.yaw_centi=imu.pitch_centi=imu.roll_centi=0
    for i,q in enumerate(R):
        q.update=lambda:None; q.age_ms=(lambda i:lambda:st["a"][i])(i); q.working=False; q.distance=None
    fw=Firmware(clock); urc=fw.module("urc_link").URCLink(4); dev=fw.module("bus_device").BusDevice(1,urc)
    py=fw.module("crawler_board").CrawlerBoard(urc,dev,enc,rcs,rct,ss,ms,imu,R[0],R[1:],None)
    sm=sb.Board(clock,enc,rcs,rct,ss2,ms2,imu,R[0],R[1:])
    def feed(k,d):
        nonlocal n
        fw.uart(k).feed(d); sm.u[k].rx+=d; py.service(); sm.service()
        for j in(1,4):
            a,b=fw.uart(j).take(),sm.u[j].take(); n+=1
            assert a==b,(seed,step,"port",j,"sent",d[:60],"python",a[:90],"smalltalk",b[:90])
            if j==1 and len(a)>5: seen.add(("error",a[4]))
    J=lambda o:(json.dumps(o,separators=r.choice([(",",":"),(", ",": ")]))+"\n").encode()
    tmo=r.choice([5,25,200]); step=-1; feed(1,build_packet(140,3,bytes([71,tmo])))
    for step in range(steps):
        clock.advance(r.choice([.02,.02,.02,.02,.1,.26,.5]))
        if r.random()<.01: clock.advance(r.uniform(3,8))
        k=r.random(); kind=r.randrange(14)
        if k<.5:
            l={0:{"type":"HELLO","n":-1.5e3},1:{"type":"MISSION-STARTED","mission_name":"a \"b\\\" {}","cat":[1,{"type":"x"},[]]},2:{"type":"MISSION-STATUS","paused":True},3:{"type":"MISSION-STATUS","paused":False,"urc":"ab"},
               4:{"type":"MISSION-ENDED"} if r.random()<.3 else {"type":"HELLO"},5:{"paused":False,"type":"MISSION-STATUS","msg":"é\t"},6:{"type":"MISSION-STATUS"},7:{"a":{"type":"MISSION-ENDED"},"b":None},8:{"type":"MISSION-STATUS","paused":False,"x":"y"*r.choice([300,349,350,351,352,360,3000])},
               9:{"type":"SHUTDOWN"} if r.random()<.3 else {"type":["HELLO"]},10:[1,2,{"type":"MISSION-ENDED"}]}.get(kind)
            d=J(l) if l is not None else {11:b"\n\n",12:b'{"type":"MISSION-ENDED"\n',13:bytes(r.randrange(256) for _ in range(30))+b"\n"}[kind]
            c=r.randrange(len(d)+1)
            feed(4,d[:c]); feed(4,d[c:])
        if r.random()<.7: feed(1,build_packet(140,3,bytes([46,r.randrange(256),r.randrange(256)])))
        if r.random()<.15:
            a,v=r.choice([(70,[r.randrange(256)]),(71,[tmo]),(72,[r.choice([0,1,6])]),(73,[r.randrange(5)]),(25,[1]),(70,[80,tmo,6,1]),(44,[0]),(45,[1,2]),(79,[1,2]),(60,[]),(101,list(b"line to the urc\n"*r.randrange(1,15)))])
            feed(1,build_packet(140,3,bytes([a]+v)))
        if r.random()<.3: feed(1,build_packet(140,2,bytes([100,r.choice([1,2,30,241,242,0])])))
        if r.random()<.1: feed(1,bytes(r.randrange(255) for _ in range(5))+build_packet(r.choice([140,7]),r.choice([1,2,9]),b""))
        st["e"]=((st["e"]+r.randrange(-3000,3000)+(1<<30))%(1<<31))-(1<<30)
        if r.random()<.02: st["e"]=r.choice([(1<<30)-1000,-(1<<30)+1000,0])
        if r.random()<.2: st["s"],st["t"]=r.choice([(0,0),(1500,1500),(800,2200),(1234,0),(0,1700),(1001,1999)])
        if r.random()<.5: st["ia"]=r.choice([0,5,99,100,254,255,256,9000]); imu.yaw_centi,imu.pitch_centi,imu.roll_centi=[r.randrange(-18000,18001) for _ in range(3)]
        for i,q in enumerate(R):
            if r.random()<.2: st["a"][i]=r.choice([0,20,199,200,249]); q.distance=r.randrange(0,4000); q.working=True
            if r.random()<.02: st["a"][i]=None; q.distance=None; q.working=False
        py.control_cycle(); dev.table[68]=sum(1<<i for i,q in enumerate(R) if not q.working); sm.control_cycle(); seen.add(("mode",py.mode)); 
        assert (ss.v,ms.v)==(ss2.v,ms2.v),(seed,step,"servos",ss.v,ms.v,ss2.v,ms2.v); n+=1
        feed(1,build_packet(140,2,bytes([0,80]))); feed(1,build_packet(140,2,bytes([26,42])))
    seen.add(("dropped",urc.lines_dropped>0)); sm.vm.close(); return n,seen
a=int(sys.argv[1]); t=time.time(); N=0; Z=set()
for seed in range(a,a+int(sys.argv[2])):
    n,z=run(seed,int(sys.argv[3])); N+=n; Z|=z
print("seeds from",a,":",N,"comparisons equal,",sorted(Z,key=str),f"{time.time()-t:.0f} s")
