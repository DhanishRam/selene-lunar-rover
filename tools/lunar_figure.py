"""Render a scientific illustration of a development window, no network needed."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator
import numpy as np

from lunar import DATA, support, terrain


def illustrate():
    site, tile = 'Site01', 13
    q, d = support(site,tile), terrain(site,tile)
    fg, muted, accent = '#f3f7f7', '#b0c4d3', '#70e4d6'
    plt.rcParams.update({'text.color':fg,'axes.labelcolor':muted,'axes.edgecolor':'#6d8492',
                         'xtick.color':muted,'ytick.color':muted,'font.size':11})
    fig=plt.figure(figsize=(16,9),facecolor='#091620')
    fig.text(.044,.92,'SELENE   /   05      +      LUNAR SURVEY',color=accent,weight='bold',size=12)
    fig.text(.955,.92,'CONNECTING RIDGE     /     SITE 01     /     WINDOW 13',
             color=muted,ha='right',size=12)
    n=np.count_nonzero(q['count'])
    fig.text(.043,.825,f'Only {n} of 143 cells contain a laser return',weight='bold',size=32)
    fig.text(.045,.768,'The white circles mark cells with at least one LOLA return. The box outlines the planner’s 36 × 24 m area.',
             color=muted,size=15)
    for i,(title,field,cmap,unit) in enumerate([
            ('Surface height',q['z'],'viridis','Elevation (m)'),
            ('Height uncertainty',q['rms'],'magma','Published RMS error (m)'),
            ('Slope on the route grid',d['slopeDeg'],'cividis','Local slope (°)')]):
        left=.055+i*.316
        ax=fig.add_axes([left,.353,.26,.35])
        ax.set_title(title,loc='left',size=16,weight='bold',pad=11)
        extent=(-32.5,32.5,-27.5,27.5) if i!=2 else (-18.5,18.5,-12.5,12.5)
        im=ax.imshow(field,cmap=cmap,interpolation='nearest',origin='lower',extent=extent,aspect='equal')
        ax.set_xlabel('Grid x from window centre (m)')
        if i==0:
            ax.set_ylabel('Grid y (m)')
        if i<2:
            yy,xx=np.nonzero(q['count'])
            ax.scatter((xx-6)*5,(yy-5)*5,facecolor='white',edgecolor='#0c1721',s=31,lw=1.2)
            ax.add_patch(Rectangle((-18,-12),36,24,fill=False,ec='white',lw=1.2,ls='--'))
        else:
            ax.set_yticks([-10,-5,0,5,10])
        cb=fig.colorbar(im,cax=fig.add_axes([left,.255,.26,.018]),orientation='horizontal')
        cb.locator=MaxNLocator(nbins=5);cb.update_ticks();cb.set_label(unit,fontsize=12)
        cb.ax.tick_params(labelsize=10)
    fig.text(.045,.102,'5 m source pixels   /   1 m navigation grid',size=15,weight='bold',color=accent)
    fig.text(.405,.102,'Interpolation cannot reveal rocks or wheel-scale hazards.',size=15)
    fig.text(.045,.049,'NASA GSFC PGDA 78     •     LRO / LOLA     •     MOON_ME DE421 south polar stereographic     •     Barker et al. (2021)',
             color=muted,size=11)
    fig.savefig(DATA/'Site01-13.png',dpi=120)
    plt.close(fig)


if __name__=='__main__':
    illustrate()
