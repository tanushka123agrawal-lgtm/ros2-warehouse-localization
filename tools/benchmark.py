"""Offline benchmark using exactly the simulation and EKF core used by the ROS nodes."""
import argparse, csv, json
from pathlib import Path
import numpy as np
from warehouse_localization.core import replay

def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--out',default='results',type=Path)
    cli.add_argument('--plot',action='store_true')
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    results=[]
    profiles=('clean','biased','compass_dropout','compass_outliers')
    for profile in profiles:
        for seed in (7,17,29):
            trace,m=replay(seed,profile)
            results.append({'profile':profile,'seed':seed,**m})
            if profile=='biased' and seed==7:
                primary=trace
                np.savetxt(args.out/'biased_seed7_trace.csv',trace,fmt='%.7f',delimiter=',',
                           comments='',header='time_s,truth_x,truth_y,truth_yaw,wheel_x,wheel_y,wheel_yaw,fused_x,fused_y,fused_yaw,wheel_error_m,fused_error_m')
    (args.out/'benchmark.json').write_text(json.dumps(results,indent=2)+'\n')
    with (args.out/'benchmark.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=results[0].keys());writer.writeheader();writer.writerows(results)
    if args.plot:
        draw(args.out,primary,next(x for x in results if x['profile']=='biased' and x['seed']==7))
    for profile in profiles:
        p=[row for row in results if row['profile']==profile]
        print(f"{profile:18s} mean RMSE (3 seeds): {np.mean([x['wheel_rmse_m'] for x in p]):.3f} m wheel / {np.mean([x['fused_rmse_m'] for x in p]):.3f} m EKF")

def draw(out,trace,m):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':11,'font.family':'DejaVu Sans','text.color':'#e9f4fc',
        'axes.labelcolor':'#ccdde9','xtick.color':'#ccdde9','ytick.color':'#ccdde9'})
    fig,ax=plt.subplots(1,2,figsize=(11.1,5.0),dpi=160)
    fig.patch.set_facecolor('#10273a')
    for q in ax:
        q.set_facecolor('#15344b')
        q.grid(True,alpha=.16,color='#b1c9dc')
        for spine in q.spines.values(): spine.set_color('#557489')
    a,b,c='#edf5fc','#faac6b','#69ebd1'
    ax[0].plot(trace[:,1],trace[:,2],color=a,linestyle='--',lw=2,label='Ground truth',zorder=5)
    ax[0].plot(trace[:,4],trace[:,5],color=b,lw=2,label='Wheel only')
    ax[0].plot(trace[:,7],trace[:,8],color=c,lw=1.8,label='Fused EKF',zorder=6)
    ax[0].set(xlabel='X position (m)',ylabel='Y position (m)',aspect='equal')
    ax[0].set_title('Trajectory around four aisles',color=a,pad=10)
    ax[1].plot(trace[:,0],trace[:,-2],color=b,lw=2,label=f"Wheel RMSE  {m['wheel_rmse_m']:.2f} m")
    ax[1].plot(trace[:,0],trace[:,-1],color=c,lw=2,label=f"Fused RMSE  {m['fused_rmse_m']:.2f} m")
    ax[1].set(xlabel='Time (s)',ylabel='Position error (m)',ylim=(0,None))
    ax[1].set_title('Error relative to ground truth',color=a,pad=10)
    for q in ax:q.legend(facecolor='#10273a',edgecolor='#52708a',labelcolor=a,fontsize=9)
    fig.text(.065,.93,'Warehouse Robot Localization',fontsize=21,weight='bold')
    fig.text(.068,.875,'SYNTHETIC ENCODER BIAS  /  SEED 7  /  OFFLINE PYTHON BENCHMARK',fontsize=9,color=c)
    fig.subplots_adjust(left=.08,right=.96,bottom=.16,top=.77,wspace=.34)
    fig.text(.068,.035,'These results describe the simulated estimator only, not physical robot or live ROS performance.',fontsize=9,color='#ccdde9')
    fig.savefig(out/'localization_results.png',facecolor=fig.get_facecolor())

if __name__=='__main__':
    main()
