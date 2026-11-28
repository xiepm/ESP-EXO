"""Compile/load the actual C legacy baseline and new first-layer observer."""
from pathlib import Path
import ctypes
import subprocess
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
SOURCES=['main/exo_phase_mapping.c','main/exo_phase_portrait.c','main/exo_event_validator.c','main/exo_geometry_observer.c']

FINGERPRINT_FILES=SOURCES+[p.replace('main/','main/include/').replace('.c','.h') for p in SOURCES]+['tools/geometry_native_bridge.c','tools/geometry_legacy_bridge.c','main/gait_estimator.c','main/include/gait_estimator.h']

def build(out,compiler=None):
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=True)
    cc=compiler or str(ROOT/'.venv/lib/python3.12/site-packages/ziglang/zig')
    cmd=[cc]+(['cc'] if Path(cc).name=='zig' else [])
    common=cmd+['-O2','-shared','-fPIC','-std=c11','-Wall','-Wextra','-Werror','-Itools/host_fakes','-Imain/include']
    for name,src in [('geometry_bridge',['tools/geometry_native_bridge.c']+SOURCES),('legacy_bridge',['tools/geometry_legacy_bridge.c','main/gait_estimator.c'])]:
        subprocess.run(common+src+['-lm','-o',str(out/(name+'.so'))],cwd=ROOT,check=True)
    return Native(out)

class Native:
    def __init__(self,out):
        ptr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        self.new=ctypes.CDLL(str(Path(out)/'geometry_bridge.so')).geometry_native_batch
        self.new.argtypes=[ctypes.c_size_t,ptr,ptr,ptr,ptr,ptr,ctypes.c_uint,ptr,ptr,ctypes.c_int,ptr];self.new.restype=ctypes.c_int
        self.old=ctypes.CDLL(str(Path(out)/'legacy_bridge.so')).geometry_legacy_batch
        self.old.argtypes=[ctypes.c_size_t,ptr,ptr,ptr,ptr];self.old.restype=ctypes.c_int
    def run(self,t,q,velocity,origin=(0.,0.),lut=None,calibrate=True,support=None):
        t,q,velocity=[np.ascontiguousarray(x,dtype=np.float64) for x in (t,q,velocity)]
        lut=np.empty((2,0),dtype=float) if lut is None else np.ascontiguousarray(lut,dtype=float)
        support=np.ones_like(lut) if support is None else np.ascontiguousarray(support,dtype=float)
        if support.shape!=lut.shape:raise ValueError("LUT support shape mismatch")
        result=np.empty((len(t),2,19),dtype=float)
        if not self.new(len(t),t,q,velocity,lut[0],lut[1],lut.shape[1],np.ascontiguousarray(origin,dtype=float),support,calibrate,result):raise ValueError('C geometry rejected configuration')
        return result
    def legacy(self,t,q,velocity):
        t,q,velocity=[np.ascontiguousarray(x,dtype=np.float64) for x in (t,q,velocity)]
        result=np.empty((len(t),2),dtype=float)
        if not self.old(len(t),t,q,velocity,result):raise ValueError('C legacy replay failed')
        return result
