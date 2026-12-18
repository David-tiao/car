"""Build original STM32 Motor.c and bsp_servo.c for isolated CPU simulation."""
import ctypes as C
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE=Path(__file__).resolve().parent
FW=HERE.parents[1]/"STM32F4"
Float4=C.c_float*4
U16x4=C.c_uint16*4
Float23=C.c_float*23

def build(directory):
    cc=shutil.which("cc")
    if not cc:
        raise RuntimeError("Host C compiler (cc) required; no automatic install")
    sources=[FW/"Control/Motor.c",FW/"Hardware/bsp_servo.c",HERE/"sil/controller.c"]
    inputs=sources+[FW/"Control/Motor.h",FW/"Hardware/bsp_servo.h",
                    FW/"App/app_runtime.c",FW/"Config/race_config.h"]+sorted((HERE/"sil").glob("*.h"))
    # Fail if the pinned firmware assumptions have changed, rather than silently
    # claiming parity. These checks are not a C parser or a hardware certification.
    runtime=(FW/"App/app_runtime.c").read_text(encoding="utf-8",errors="replace")
    race=(FW/"Config/race_config.h").read_text(encoding="utf-8",errors="replace")
    compact="".join(runtime.split())
    for snippet in ("0.04f,0.093f,0.11f,1.0f,440.0f",
                    "&htim2,2.5f,1.60f,0.0f,1,1","&htim3,2.5f,1.60f,0.0f,1,-1",
                    "&htim4,2.5f,1.60f,0.0f,-1,1","&htim5,2.5f,1.60f,0.0f,-1,-1"):
        if snippet not in compact:raise ValueError("Firmware configuration changed: "+snippet)
    for snippet in ("RACE_PICK_GRIPPER_SPEED_DPS 720.0f","RACE_PICK_GRIPPER_ACCEL_DPS2 1000.0f",
                    "RACE_PICK_GRIPPER_CLOSE_DEG 140.0f"):
        if snippet not in " ".join(race.split()):raise ValueError("Servo configuration changed: "+snippet)
    lib=directory/"libcar_sil.so"
    cmd=[cc,"-std=c99","-O2","-fPIC","-shared","-Wall","-Wextra","-Werror",
         "-I"+str(HERE/"sil"),"-I"+str(FW/"Control"),"-I"+str(FW/"Hardware"),
         *map(str,sources),"-lm","-o",str(lib)]
    subprocess.run(cmd,check=True,timeout=60)
    meta={"compiler":subprocess.check_output([cc,"--version"],text=True).splitlines()[0],
          "sources":{str(p.relative_to(HERE.parents[1])):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}}
    return Bridge(lib),meta

class Bridge:
    def __init__(self,path):
        self.lib=C.CDLL(str(path))
        self.lib.sil_reset.argtypes=[];self.lib.sil_reset.restype=None
        self.lib.sil_tick.argtypes=[C.POINTER(C.c_uint16),C.POINTER(C.c_float),C.c_float,C.POINTER(C.c_float)]
        self.lib.sil_tick.restype=None
    def reset(self):
        self.lib.sil_reset()
    def tick(self,counts,targets,servo):
        out=Float23()
        self.lib.sil_tick(U16x4(*counts),Float4(*targets),float(servo),out)
        return list(out)

def self_test(bridge):
    bridge.reset()
    out=bridge.tick([0]*4,[200]*4,140)
    if out[20]>=140 or out[22]<500 or out[22]>2500:
        raise AssertionError("Servo profile must ramp")
    # Synthetic register fixture, not a plant or MuJoCo test.
    for i in range(2,1001):
        n=i//5
        out=bridge.tick([n,(-n)%65536,n,(-n)%65536],[200]*4,140)
        if any(abs(x)>1.00001 for x in out[:4]):raise AssertionError("PWM saturation")
        if any(out[12+j] and out[16+j] for j in range(4)):raise AssertionError("Dual PWM")
    if any(abs(x-200)>1 for x in out[4:8]):raise AssertionError("Encoder sign/window")
    if any(abs(x-200)>1 for x in out[8:12]):raise AssertionError("Target ramp")
    if abs(out[20]-140)>.3 or int(out[22])!=1280:raise AssertionError("Servo endpoint")
    mask = C.c_uint32.in_dll(bridge.lib, "sil_primask")
    if mask.value != 0:raise AssertionError("IRQ mask not restored")
    mask.value = 1
    bridge.tick([n,(-n)%65536,n,(-n)%65536],[200]*4,140)
    if mask.value != 1:raise AssertionError("Nested IRQ mask not restored")
    bridge.reset()
    return {"status":"PASS","test":"original C synthetic timer and servo fixture","ticks":1000}

if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="car-sil-test-") as p:
        b,m=build(Path(p))
        print(json.dumps({**m,"self_test":self_test(b)},indent=2))
