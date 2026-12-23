"""Stage the channel PID examples; software validation gains, not calibrated vehicles. W16 (D28): the original four-channel algorithms are gone."""
import argparse
import hashlib
import json
from pathlib import Path
from control_bench import CONTROL

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--control-plugin',type=Path,default=CONTROL)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    # ADR-0118: one set of gains per vehicle model, checked by scripts/test-control-channel-speed.py; not tuned on a real vehicle.
    names=('kp','ki','kd','outputLimit','integralLimit','derivativeFilterSeconds','feedforward')
    vehicles=dict(BlueROV2=dict(surge=(60,40,0,60,50,.2,0),sway=(60,40,0,60,50,.2,0),depth=(80,8,60,60,30,.1,0),roll=(4,.5,1.5,4,2,.05,0),pitch=(4,.5,1.5,4,2,.05,0),heading=(5,.2,2.5,5,2,.05,0)),
        LAUV=dict(surge=(40,15,0,20,18,.1,0),sway=(40,15,0,20,15,.1,0),depth=(6,.1,4,6,3,.05,0),roll=(6,.1,4,6,3,.05,0),pitch=(6,.1,4,6,3,.05,0),heading=(6,.1,4,6,3,.05,0)),
        合成模型=dict(surge=(200,40,0,150,100,0,0),sway=(200,40,0,90,80,0,0),depth=(42,.1,90,100,100,0,0),roll=(12,.02,15,20,20,0,0),pitch=(18,.03,24,40,40,0,0),heading=(18,.03,24,40,40,0,0)))
    plugin=hashlib.sha256(args.control_plugin.read_bytes()).hexdigest()
    templates={f'00-通道PID-{vehicle}-软件验证':dict(id='oceansim-channel-pid-v1',pluginSha256=plugin,everySteps=5,channels=[dict(id=i,**dict(zip(names,v))) for i,v in gains.items()]) for vehicle,gains in vehicles.items()}
    for name,value in templates.items():(args.output/(name+'.json')).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(f'{len(templates)} channel PID software examples staged')

if __name__=='__main__':main()
