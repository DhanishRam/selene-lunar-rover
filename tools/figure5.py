"""Render the factorial study figure directly from the published table and first map."""
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.ticker import FuncFormatter
import factorial5 as exp

data = exp.score(exp.EVIDENCE)
if data != json.loads((exp.EVIDENCE/'factorial.json').read_text()):
    raise SystemExit('Regenerate the summary before plotting')
seed = exp.SEEDS.start
terrain = exp.nav5.synthetic(seed)
mask = exp.nav5.inflate(terrain['blocked'])
ink, muted, teal, amber = '#102e3a','#48616b','#007567','#ae481c'
plt.rcParams.update({'font.family':'DejaVu Sans', 'font.size':11,'text.color':ink,
    'axes.labelcolor':muted,'xtick.color':muted,'ytick.color':muted,'axes.spines.top':False,
    'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False})
fig = plt.figure(figsize=(13,5.6), facecolor='white')
fig.text(.043,.91,'A gentler route and a slower drive have different costs',size=21,weight='bold')
fig.text(.043,.84,'200 synthetic maps    /    800 assignments    /    188 maps with four arrivals',size=12,color=muted)
ax = fig.add_axes([.046,.17,.405,.57])
ax.text(0,1.055,'First map  ·  planned routes',transform=ax.transAxes,weight='bold',size=13)
colors = LinearSegmentedColormap.from_list('rock',['#eef5f3','#cadfdc','#87a8af'])
ax.imshow(terrain['z'],cmap=colors,origin='lower',interpolation='bilinear')
ax.contour(terrain['z'],levels=9,colors='#52727d',linewidths=.5,alpha=.56)
y,x=np.where(terrain['blocked'])
ax.scatter(x,y,c=ink,marker='s',s=59,lw=0,alpha=.74)
for cost,c,style,label in [('distance',amber,'-','Distance'),('grade',teal,'--','Grade cost')]:
    path,_=exp.nav5.astar(terrain,mask,cost)
    x,y=zip(*path)
    ax.plot(x,y,color='white',lw=5.8,linestyle=style)
    ax.plot(x,y,color=c,lw=3.2,linestyle=style,label=label)
ax.scatter([2,34],[12,12],s=85,c=ink,edgecolors='white',linewidths=1.6,zorder=5)
ax.set(xticks=[],yticks=[],xlim=(-.5,36.5),ylim=(-.5,24.5))
ax.legend(loc='lower center',bbox_to_anchor=(.5,-.205),frameon=False,ncol=2,handlelength=3)
ax = fig.add_axes([.54,.24,.407,.45])
ax.text(0,1.225,'Mean energy change  ·  mWh',transform=ax.transAxes,weight='bold',size=13)
ax.axvline(0,color='#77919a',lw=1.1,zorder=0)
ax.set_axisbelow(True)
ax.set(xlim=(-12,27),ylim=(-.36,3.62),yticks=[],xticks=[-10,0,10,20])
ax.tick_params(length=0,pad=9)
ax.xaxis.set_major_formatter(FuncFormatter(lambda v,_: f'{v:+.0f}' if v else '0'))
ax.grid(axis='x',color='#d8e1e4',lw=.8)
for y,(name,key) in enumerate([('Combined vs baseline','D-A'),('Interaction','interaction'),
                               ('Speed cap','cap'),('Grade cost','route')]):
    x,lo,hi=np.array(data['Wh']['effects'][key])*1000
    c = teal if key=='route' else amber if key=='cap' else ink
    ax.text(-12,y+.28,name,color=ink,fontsize=11.5,weight='medium')
    ax.text(26.8,y+.28,f'{x:+.2f}',ha='right',fontsize=12,color=c,weight='bold')
    ax.plot([lo,hi],[y,y],color=c,lw=2.3,marker='|',ms=11,mew=1.7)
    ax.plot(x,y,'o',color=c,ms=8,mec='white',mew=.8)
ax.text(0,-.31,'Whiskers show 95% paired bootstrap intervals.',transform=ax.transAxes,color=muted)
fig.text(.043,.034,'Terrain shading shows elevation. Dark cells are blocked. The interval estimates use complete maps only.',color=muted,fontsize=10)
fig.savefig(exp.EVIDENCE/'factorial.png',dpi=160)
