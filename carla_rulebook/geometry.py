"""CommonRoad road geometry and reference-route coordinates.

Project-owned implementation; not a wrapper around archived scripts.
"""
from __future__ import annotations
import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union

"""Route function """
def read_route(path: Path):
    # Reads a reference route from a CSV file
    # Removes duplicate, or extremely close adjacent points
    # Rejects missing or non-finite coordinates
    # Caclulates cumulative route distance s
    with Path(path).open(newline='', encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    if len(rows)<2:
        raise ValueError('Route must have at least two waypoints')
    output=[]
    for row in rows:
        x,y=float(row['x_m']),float(row['y_m'])
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Non-finite waypoint coordinates')
        if output and math.hypot(x-output[-1][1],y-output[-1][2])<1e-7:
            continue
        s=output[-1][0]+math.hypot(x-output[-1][1],y-output[-1][2]) if output else 0.0
        output.append((s,x,y))
    if len(output)<2:
        raise ValueError('All waypoint positions are identical')
    return output

"""CARLA world functions"""
def pose_at(route,s):
    # Gets the position and heading at a route station s
    if s<0 or s>route[-1][0]+1e-7:
        raise ValueError('Station outside route')
    for a,b in zip(route,route[1:]):
        if s<=b[0] or b is route[-1]:
            k=max(0.,min(1.,(s-a[0])/(b[0]-a[0])))
            return a[1]+k*(b[1]-a[1]), a[2]+k*(b[2]-a[2]), math.atan2(b[2]-a[2],b[1]-a[1])
    raise ValueError('Empty route')


def route_projection(route,x,y):
    # Projects a world point (x,  y) onto the nearest route segment
    best=None
    for a,b in zip(route,route[1:]):
        dx,dy=b[1]-a[1],b[2]-a[2]
        size=dx*dx+dy*dy
        if size<1e-12:continue
        u=max(0.,min(1.,((x-a[1])*dx+(y-a[2])*dy)/size))
        px,py=a[1]+u*dx,a[2]+u*dy
        distance=(x-px)**2+(y-py)**2
        station=a[0]+u*(b[0]-a[0])
        offset=(dx*(y-a[2])-dy*(x-a[1]))/math.sqrt(size)
        yaw=math.atan2(dy,dx)
        if best is None or distance<best[0]-1e-10 or (abs(distance-best[0])<1e-10 and station>best[1]):
            best=(distance,station,offset,yaw)
    if best is None:raise ValueError('No usable route segments')
    return best[1:]


def world_xy(route,station,lateral):
    # Converts route coordinates into world coordinates
    x,y,yaw=pose_at(route,station)
    return (x-lateral*math.sin(yaw),y+lateral*math.cos(yaw))


def vehicle_rectangle(x,y,yaw,length,width):
    # Creates a shapely rectangle representing a vehicle footprint
    along=(math.cos(yaw),math.sin(yaw))
    cross=(-math.sin(yaw),math.cos(yaw))
    points=[(x+sx*length/2*along[0]+sy*width/2*cross[0],
             y+sx*length/2*along[1]+sy*width/2*cross[1])
            for sx,sy in ((1,1),(1,-1),(-1,-1),(-1,1))]
    return Polygon(points)

"""XML operations"""

def _name(tag):
    # Extract a bare XML element name
    return tag.split('}')[-1]


def _child(node,name):
    # Finds an immediate child XML element with specified name
    return next((x for x in node if _name(x.tag)==name),None)


def _points(bound):
    # Extracts (x, y) coordinates from a CommonRoad lanelet boundary
    if bound is None:return []
    result=[]
    for p in bound:
        if _name(p.tag)!='point':continue
        x,y=_child(p,'x'),_child(p,'y')
        if x is None or y is None:continue
        result.append((float(x.text),float(y.text)))
    return result


def read_road(path, lanelet_ids=(39,38,40,58,60)):
    """Read lanelet polygons directly from CommonRoad XML, without old helper scripts.

    Does not modify geometries silently. Explicitly validates requested IDs.
    """
    root=ET.parse(path).getroot()
    poly=[];seen=set();all_ids=set()
    for lanelet in root.iter():
        if _name(lanelet.tag)!='lanelet':continue
        try:lid=int(lanelet.attrib['id'])
        except (KeyError,ValueError):continue
        all_ids.add(lid)
        if lid not in lanelet_ids:continue
        left=_points(_child(lanelet,'leftBound'))
        right=_points(_child(lanelet,'rightBound'))
        if len(left)<2 or len(right)<2:raise ValueError(f'Lanelet {lid}: missing boundary points')
        g=Polygon(left+list(reversed(right)))
        if not g.is_valid or g.is_empty or g.area<=0:
            raise ValueError(f'Lanelet {lid}: invalid polygon')
        poly.append(g);seen.add(lid)
    if set(lanelet_ids)-seen:
        raise ValueError(f'Missing lanelets {sorted(set(lanelet_ids)-seen)} from map')
    road=unary_union(poly)
    if not road.is_valid or road.is_empty:
        raise ValueError('Lanelet road union is invalid')
    return road,len(all_ids)
