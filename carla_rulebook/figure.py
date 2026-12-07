"""Canonical measured-coordinate route visualization (Matplotlib, optional)."""
from __future__ import annotations
from shapely.geometry import box

BLUE='#709DB6'
SAND='#C2A37C'


def _fill(ax,geom):
    if geom.is_empty:return
    if geom.geom_type=='Polygon':
        x,y=geom.exterior.xy
        ax.fill(x,y,color='#B7BBC2',alpha=.30,zorder=0)
    elif geom.geom_type in ('MultiPolygon','GeometryCollection'):
        for piece in geom.geoms:_fill(ax,piece)


def plot(path,route,road,hard,traces,scenario,source='proxy'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(11,5.6))
    coords=[(float(r['x_m']),float(r['y_m'])) for trace in traces.values() for r in trace]
    coords.extend([hard.centroid.coords[0]])
    xmin=min(x for x,y in coords)-5.;xmax=max(x for x,y in coords)+5.
    ymin=min(y for x,y in coords)-4.;ymax=max(y for x,y in coords)+4.
    _fill(ax,road.intersection(box(xmin,ymin,xmax,ymax)))
    ax.plot([p[1] for p in route],[p[2] for p in route],':',lw=1.,color='#6E7480',label='CommonRoad centerline')
    if source not in ('proxy', 'original'):
        raise ValueError('Unknown planning source')
    description = 'Original Rulebook' if source == 'original' else 'Proxy'
    for key,color,label in [('safety_first',BLUE,'Safety-first'),('corridor_first',SAND,'Corridor-first')]:
        trace=traces[key]
        ax.plot([float(r['x_m']) for r in trace],[float(r['y_m']) for r in trace],lw=2.5,color=color,label=label+' ('+description+')',zorder=3)
        ax.scatter([float(trace[-1]['x_m'])],[float(trace[-1]['y_m'])],color=color,s=30,zorder=4)
    x,y=hard.exterior.xy;ax.fill(x,y,color='#DAAD77',alpha=.52,label='Modeled hard obstacle')
    ax.set_xlim(xmin,xmax);ax.set_ylim(ymin,ymax)
    ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.16)
    ax.set_xlabel('CommonRoad X (m)');ax.set_ylabel('CommonRoad Y (m)')
    ax.set_title(f'Town01 • {scenario} • offline {description} planning',fontsize=12)
    ax.legend(loc='upper right',fontsize=9)
    fig.tight_layout();fig.savefig(path,dpi=180);plt.close(fig)
