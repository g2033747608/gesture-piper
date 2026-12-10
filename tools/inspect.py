"""Read the running service, or explicitly inspect CAN with the service stopped."""
import argparse,json
from urllib.request import urlopen

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',type=int,default=8014)
    p.add_argument('--standalone',action='store_true',help='服务未运行时单独读取设备，仍遵守 CAN 独占锁')
    a=p.parse_args()
    if a.standalone:
        from collection.timeline import ROOT,config,write
        from collection.piper_robot import PiperRobot
        from .commissioning import probe
        import time
        station,safety,_=config();folder=ROOT/'.local/checks/inspect'/time.strftime('%Y%m%d-%H%M%S')
        folder.mkdir(parents=True,exist_ok=False)
        robot=PiperRobot(station,safety,folder)
        try:
            result=probe(robot,safety,'inspect',lambda e:None)
            write(folder/'result.json',result)
        finally:robot.close()
    else:
        with urlopen('http://127.0.0.1:%d/api/status'%a.port,timeout=3) as response:result=json.load(response)
        result.pop('token',None);result.pop('lease',None)
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
