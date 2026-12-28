"""Internal mode aliases, sharing a single navigation composition."""
from dataclasses import dataclass
import argparse
import re

@dataclass(frozen=True)
class Mode:
    name: str
    factory_module: str
    localization: str

MODES = {
    'gps_navigation': Mode('gps_navigation','robot_launch.bringup.network_nav','fcu_fused'),
    'network_nav': Mode('network_nav','robot_launch.bringup.network_nav','fcu_fused'),
    'lidar_mapping': Mode('lidar_mapping','robot_launch.bringup.lidar_mapping','lio_mapping'),
}
EXTERNAL_SWITCHES=('use_go2w_driver','use_mid360','use_mavros','use_foxglove')

def get_mode(name):
    if name not in MODES: raise ValueError('Unknown mode: '+str(name))
    return MODES[name]

def require_ready(name):
    get_mode(name)

def resolve_options(name, options):
    mode=get_mode(name)
    for key in EXTERNAL_SWITCHES:
        if str(options.get(key,'false')).lower()!='false':
            raise ValueError(key+' belongs to the hardware launch')
    resolved={k:v for k,v in options.items() if k not in EXTERNAL_SWITCHES}
    ns=str(options.get('robot_namespace','robot_1')).strip('/')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*',ns):
        raise ValueError('Invalid namespace')
    resolved['robot_namespace']=ns
    source=options.get('localization_source','auto')
    if source not in ('auto',mode.localization): raise ValueError('Invalid localization source')
    resolved['localization_source']=mode.localization
    for key in ('mqtt','inspection_search_mode','use_sim_time'):
        val=str(options.get(key,'false')).lower()
        if val not in ('true','false'): raise ValueError('Invalid '+key)
        resolved[key]=val
    return resolved

def describe(name,options):
    cfg=resolve_options(name,options)
    return (f'nav_mode={name} namespace={cfg["robot_namespace"]} localization={cfg["localization_source"]}; '
            + ('independent mapping LIO/backend' if name=='lidar_mapping' else
               'resident LIO + NDT + FCU; GPS fusion '+('enabled' if name=='gps_navigation' else 'disabled')))

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    parser.add_argument('arguments',nargs='*')
    args=parser.parse_args(argv)
    try:
        options=dict(arg.split(':=',1) for arg in args.arguments)
        print(describe(options.get('nav_mode','gps_navigation'), options))
    except ValueError as e:
        parser.exit(2,str(e)+'\n')
if __name__=='__main__': main()
