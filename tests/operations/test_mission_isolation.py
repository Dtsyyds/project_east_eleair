import json
from pathlib import Path
import subprocess
import sys


ROOT=Path(__file__).resolve().parents[2]


def test_kernel_network_exec_ioctl_and_python_device_denials():
    source=r'''
import ctypes,json,os,socket,subprocess,sys
sys.path.insert(0,'packages/inspection_runtime/src')
from inspection_runtime.mission_isolation import isolate
result={'guard':isolate()};libc=ctypes.CDLL(None,use_errno=True)
fd=libc.socket(2,1,0);result['kernel_socket_denied']=fd==-1 and ctypes.get_errno()==1
if fd>=0:os.close(fd)
fd=os.open('/dev/null',os.O_RDONLY)
result['kernel_ioctl_denied']=libc.ioctl(fd,0,0)==-1 and ctypes.get_errno()==1
os.close(fd)
for key,call in [('python_socket',lambda:socket.socket()),('device',lambda:open('/dev/tty','rb')),('exec',lambda:subprocess.run(['/bin/true']))]:
 try:call();result[key]=False
 except PermissionError:result[key]=True
print(json.dumps(result))
'''
    run=subprocess.run([sys.executable,'-c',source],cwd=ROOT,capture_output=True,text=True,timeout=20,check=True)
    result=json.loads(run.stdout)
    assert all(result[k] for k in ('kernel_socket_denied','kernel_ioctl_denied','python_socket','device','exec'))
