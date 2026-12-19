#!/usr/bin/env python3
"""Plot real controller CSV; do not infer tag-error performance from NED paths."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p=argparse.ArgumentParser(); p.add_argument('csv',type=Path); p.add_argument('--output',type=Path)
    a=p.parse_args(); data=np.atleast_1d(np.genfromtxt(a.csv,delimiter=',',names=True,dtype=None,encoding='utf-8'))
    out=a.output or a.csv.with_suffix('.png')
    t=data['time_s']-data['time_s'][0]
    fig,axes=plt.subplots(4,1,figsize=(11,11),sharex=True)
    track=(data['state']=='TRACK') & (data['tag_fresh']==1)
    for field,label in [('e_forward_m','forward (m)'),('e_right_normalized','right (du/fx)'),('e_down_normalized','down (dv/fy)')]:
        axes[0].plot(t,np.where(track,data[field],np.nan),label=label)
    axes[0].set_ylabel('Tag error'); axes[0].legend(); axes[0].grid(True)
    for field,label in [('v_north_mps','N'),('v_east_mps','E'),('v_down_limited_mps','D')]: axes[1].plot(t,data[field],label=label)
    axes[1].set_ylabel('Velocity (m/s)'); axes[1].legend(); axes[1].grid(True)
    for axis in ['n','e','d']:
        axes[2].plot(t,data['current_'+axis],label=axis.upper()+' actual')
        axes[2].plot(t,data['target_'+axis],'--',label=axis.upper()+' target')
    axes[2].set_ylabel('NED (m)'); axes[2].legend(ncol=3); axes[2].grid(True)
    codes={'waiting':0,'ready':1,'prestream':2,'request_offboard':3,'request_arm':4,'tracking':5,'HOLD':6,'TRACK':7,'TRACK_LOST_GRACE':8,'aborted':9}
    axes[3].step(t,[codes.get(s,-1) for s in data['state']],where='post')
    axes[3].set_yticks(list(codes.values()),list(codes)); axes[3].set_xlabel('Time since start (s)'); axes[3].grid(True)
    fig.suptitle('AprilTag tracking — '+('PX4 commands enabled' if np.any(data['enabled']) else 'PREVIEW / no PX4 commands'))
    fig.tight_layout(); fig.savefig(out,dpi=160); print(out)

if __name__=='__main__': main()
