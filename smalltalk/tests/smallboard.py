"""The Smalltalk Crawler in build/mst, where Crawler's simulator has its MicroPython firmware."""
import sys, types, subprocess, os
HERE = os.path.dirname(os.path.abspath(__file__)); MST = os.environ.get("MST", os.path.join(HERE, "..", "..", "..", "MicroSmalltalk"))
C = os.path.join(HERE, "..", "..", "python"); sys.path.insert(0, C); sys.dont_write_bytecode = True
from crawler import sim
from crawler.firmware import FakeUART
END="----\na TranscriptStream\n"
class VM:
    def __init__(s):
        s.p=subprocess.Popen([os.path.join(MST,"build/mst"),os.path.join(HERE,"..","build","crawler_test.img")],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1)
        s.ask('[Robot isNil] whileTrue: [Smalltalk wait: 1]. Smalltalk wait: 5')
    def ask(s,line):
        s.p.stdin.write(line+"\nTranscript show: '----'; cr\n"); s.p.stdin.flush(); out=""
        while not out.endswith(END):
            l=s.p.stdout.readline()
            if not l: raise RuntimeError(out)
            out+=l
        out=out[:-len(END)].strip()
        if "Error" in out or "Crawler:" in out: raise RuntimeError(line[:300]+" => "+out)
        return out
    def close(s): s.p.kill(); s.p.wait()
lit=lambda b:"#["+" ".join(map(str,b))+"]"
ints=lambda t:[int(x) for x in t.strip("#[]() ").split()]
nil=lambda v:"nil" if v is None else str(int(v))
class Board:
    vms=[]
    def __init__(s,clock,enc,rcs,rct,ss,ms,imu,front,back):
        s.clock=clock; s.parts=(enc,rcs,rct,ss,ms,imu,front,back); s.vm=VM(); Board.vms.append(s.vm)
        s.u={1:FakeUART(1),4:FakeUART(4)}; s.position(1500,1500)
    def ms(s): return int(s.clock()*1000)%(1<<30)
    def position(s,a,b): s.parts[3].position(a); s.parts[4].position(b)
    def service(s):
        for n,name in ((4,"Urc"),(1,"Master")):
            u=s.u[n]
            if u.rx:
                d=bytes(u.rx); u.rx.clear()
                for i in range(0,len(d),700): s.vm.ask(f"Now := {s.ms()}. {name} write: {lit(d[i:i+700])}. 0")
        for n,name in ((1,"Master"),(4,"Urc")):
            r=ints(s.vm.ask(f"{name} read")); 
            if r: s.u[n].write(bytes(r))
    def control_cycle(s):
        enc,rcs,rct,ss,ms,imu,front,back=s.parts
        for x in (imu,front,*back): x.update()
        s.service(); e=enc.value(); e=(e+(1<<30))%(1<<31)-(1<<30)
        R=[front,*back]
        a,b=ints(s.vm.ask(f"Main at: {s.ms()} steering: {nil(rcs.signal() or None)} throttle: {nil(rct.signal() or None)} encoder: {e} imu: {{{imu.yaw_centi}. {imu.pitch_centi}. {imu.roll_centi}}} age: {nil(imu.age_ms())} ranges: {{{'. '.join(nil(x.distance) for x in R)}}} ages: {{{'. '.join(nil(getattr(x,'age_ms')() if x.working else None) for x in R)}}}"))
        s.position(a,b)
def start_board(self,clock):
    front,back=self.range_sensors
    self.board=Board(clock,self.encoder,self.rc_steering,self.rc_throttle,self.steering_servo,self.motor_servo,self.imu,front,back)
    self.firmware=types.SimpleNamespace(uart=lambda n:self.board.u[n],printed=[])
