"""Read-only BLE waveform/trace link comparison. No actuator/configuration writes."""
import asyncio,json,struct,time,argparse
from pathlib import Path
from bleak import BleakClient,BleakScanner
SERVICE='f7a1000{}-6b5a-4d92-9e7c-3a1c8b640001'
async def run(args):
 result={'profiles':[],'requests':[]}
 device=await BleakScanner.find_device_by_address('84:C7:BB:4A:90:EA',timeout=8)
 if not device:raise RuntimeError('Target board not advertising')
 async with BleakClient(device,timeout=15) as c:
  pending={};seq=200;packets=[]
  def response(_,data):
   if len(data)>3 and data[2] in pending:pending.pop(data[2]).set_result(bytes(data))
  def notify(_,data):packets.append({'host':time.monotonic(),'wire':bytes(data).hex()})
  async def request(op,payload=b''):
   nonlocal seq
   assert op in [1,2,8,23,24,44]
   seq+=1;future=asyncio.get_running_loop().create_future();pending[seq]=future
   await c.write_gatt_char(SERVICE.format(2),bytes([1,op,seq,len(payload)])+payload,response=True)
   reply=await asyncio.wait_for(future,5);result['requests'].append({'op':op,'payload':payload.hex(),'reply':reply.hex()});return reply
  await c.start_notify(SERVICE.format(3),response)
  await c.start_notify(SERVICE.format(4),notify)
  result['info']=(await request(1)).hex();result['before']=(await request(2)).hex()
  assert bytes.fromhex(result['before'])[4]==1, 'Requires IDLE'
  assert not bytes.fromhex(result['before'])[5]&0x1c, 'Output must be off'
  status=await request(8);assert status[4]==0, 'Another stream is active'
  result['capability']=(await request(44)).hex();result['mtu_note']='Read negotiated MTU from firmware ble_status; BlueZ property may be default'
  for name,bits in [('phases',0xa07f),('trace',0xb07f)]:
   packets=[];reply=await request(23,struct.pack('<BH',10,bits));assert reply[4]==0,reply.hex()
   print('CAPTURING',name,flush=True)
   profile={'name':name,'packets':packets,'status':None};result['profiles'].append(profile)
   try:
    await asyncio.sleep(args.seconds)
    profile['status']=(await request(8)).hex()
    await request(24)
   except Exception as error:
    profile['error']=repr(error)
    raise
   finally:Path(args.output).write_text(json.dumps(result))
  result['after']=(await request(2)).hex()
 Path(args.output).write_text(json.dumps(result))
 for profile in result['profiles']:
  waves={};trace=0
  for n in profile['packets']:
   b=bytes.fromhex(n['wire'])
   for i in range(0,len(b),20):
    f=b[i:i+20]
    if len(f)!=20:continue
    if f[1] in [1,9] and f[2]==1:waves[int.from_bytes(f[6:10],'little')]=f
    if f[1]==8:trace+=1
  print(profile['name'], 'position samples',len(waves),'drop flags',sum(bool(f[3]&4) for f in waves.values()),'trace pages',trace, 'status',profile['status'],flush=True)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=12);asyncio.run(run(p.parse_args()))
