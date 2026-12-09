#!/usr/bin/env python3
"""Plot pressure-sensor voltage over time for a recorded force run, with the path phase and progress.

    python3 tools/plot_force_run.py                 # most recent run in ~/.ros/pinchy_force
    python3 tools/plot_force_run.py --ago 600       # the last run that started within 10 minutes
    python3 tools/plot_force_run.py --start 00:41:00 --end 00:42:00 --save out.png

Top: filtered/raw voltage with the touch and hold thresholds; background colour shows the controller phase.
Middle: commanded normal offset (pen pushed below the path) and encoder tip height.
Bottom: how far along the path the trajectory is (trajectory time), so dips can be matched to the part of the path.
"""
import argparse,glob,json,os,time,datetime
COLORS=dict(acquiring_contact='#fde7b0',regulating='#c9f2c9',recovering_contact='#f8c6c6',unloading='#cfe3ff',fault='#ff9b9b',complete='#e6e6e6')
def load(start,end):
    rows=[]
    for f in sorted(glob.glob(os.path.expanduser('~/.ros/pinchy_force/*.jsonl')),key=os.path.getmtime)[-3:]:
        for line in open(f,errors='ignore'):
            try:d=json.loads(line)
            except ValueError:continue
            t=d.get('time_unix')
            if t is None or (start and t<start) or (end and t>end):continue
            m=d.get('motion') or {};fc=m.get('force_control') or {};p=m.get('current_pose_xyz_rpy_deg')
            rows.append(dict(t=t,v=d.get('filtered_voltage_v'),raw=d.get('voltage_v'),phase=fc.get('phase') or 'idle',off=(fc.get('normal_offset') or 0)*1000,
                traj=fc.get('trajectory_time'),z=p[2]*1000 if p else None,x=p[0]*1000 if p else None,y=p[1]*1000 if p else None,stage=m.get('stage')))
    return sorted(rows,key=lambda r:r['t'])
def last_run(rows):
    starts=[i for i,r in enumerate(rows) if r['phase']=='acquiring_contact' and (i==0 or rows[i-1]['phase']!='acquiring_contact')]
    if not starts:return rows
    i=starts[-1];j=next((k for k in range(i,len(rows)) if rows[k]['phase'] in ('idle',) and k>i+5),len(rows)-1)
    return rows[max(0,i-50):min(len(rows),j+50)]
def clock(s):
    h,m,sec=map(float,s.split(':'));d=datetime.datetime.now().replace(hour=int(h),minute=int(m),second=0,microsecond=0)
    return d.timestamp()+sec
def main():
    a=argparse.ArgumentParser();a.add_argument('--ago',type=float,default=3600);a.add_argument('--start');a.add_argument('--end');a.add_argument('--save');a=a.parse_args()
    start=clock(a.start) if a.start else time.time()-a.ago;end=clock(a.end) if a.end else None
    rows=load(start,end);rows=rows if a.start else last_run(rows)
    if not rows:raise SystemExit('No force samples in that window')
    import matplotlib
    if a.save:matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t0=rows[0]['t'];T=[r['t']-t0 for r in rows]
    fig,ax=plt.subplots(3,1,sharex=True,figsize=(13,8),gridspec_kw=dict(height_ratios=[3,2,1.3]))
    k=0
    while k<len(rows):
        j=k
        while j+1<len(rows) and rows[j+1]['phase']==rows[k]['phase']:j+=1
        c=COLORS.get(rows[k]['phase'])
        if c:
            for x in ax:x.axvspan(T[k],T[j],color=c,lw=0)
            ax[0].text((T[k]+T[j])/2,1,rows[k]['phase'].replace('_contact','').replace('regulating','drawing'),transform=ax[0].get_xaxis_transform(),ha='center',va='bottom',fontsize=8)
        k=j+1
    ax[0].plot(T,[r['raw'] for r in rows],color='#999',lw=.6,label='raw V');ax[0].plot(T,[r['v'] for r in rows],color='k',lw=1.2,label='filtered V')
    air=[r['v'] for r in rows if r['phase'] in ('idle','acquiring_contact')][:20]
    if air:
        b=max(air)
        from pinchy_motion.force_control import TOUCH_DROP_V,LIGHT_DROP_V,NEAR_OVERLOAD_DROP_V,OVERLOAD_DROP_V
        free=max(3.41,max(r['v'] for r in rows))   # thresholds for load are from free air (Dec 9), touch from the pre-stroke reading
        ax[0].axhline(b-TOUCH_DROP_V,color='#b00',ls='--',lw=.8,label=f'touch (pre-stroke -{TOUCH_DROP_V:.2f} V)')
        for drop,name,style in ((LIGHT_DROP_V,f'light: push deeper (free air -{LIGHT_DROP_V:.2f} V)','-.'),(NEAR_OVERLOAD_DROP_V,f'back off (-{NEAR_OVERLOAD_DROP_V:.2f} V)','-.'),(OVERLOAD_DROP_V,f'overload (-{OVERLOAD_DROP_V:.2f} V)',':')):
            ax[0].axhline(free-drop,color='#b00',ls=style,lw=.8,label=name)
    ax[0].set_ylabel('sensor V');ax[0].legend(loc='lower left',fontsize=8);ax[0].set_title('Pressure sensor, '+time.strftime('%H:%M:%S',time.localtime(t0)))
    ax[1].plot(T,[r['off'] for r in rows],color='tab:blue',label='normal offset (mm, commanded push)')
    ax[1].plot(T,[r['z'] for r in rows],color='tab:orange',label='encoder tip Z (mm)');ax[1].legend(loc='lower left',fontsize=8);ax[1].set_ylabel('mm')
    near=[v for r in rows if r['phase'] not in ('idle',None) for v in (r['off'],r['z']) if v is not None]
    if near:ax[1].set_ylim(min(near)-2,max(near)+2)   # ignore the approach from far above
    ax[1].text(.99,.04,'offset is logged a few times a second; the controller updates every 20 ms',transform=ax[1].transAxes,ha='right',fontsize=7,color='#555')
    ax[2].plot(T,[r['traj'] for r in rows],color='tab:green',label='path time (s)');ax2=ax[2].twinx()
    ax2.plot(T,[r['y'] for r in rows],color='tab:purple',lw=.8,label='tip Y (mm)');ax[2].set_ylabel('path time s');ax2.set_ylabel('tip Y mm',color='tab:purple')
    ax[2].set_xlabel('seconds');ax[2].legend(loc='upper left',fontsize=8)
    fig.tight_layout()
    if a.save:fig.savefig(a.save,dpi=110);print(a.save)
    else:plt.show()
if __name__=='__main__':main()
