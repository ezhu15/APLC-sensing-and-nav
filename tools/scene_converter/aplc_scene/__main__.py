import argparse
import json
from pathlib import Path
from .map import convert_snapshot, load_map, write_map
from .gazebo import export
from . import nav


def main():
    parser = argparse.ArgumentParser(description='APLC portable scene converter')
    commands = parser.add_subparsers(dest='command', required=True)
    imp = commands.add_parser('import-quest', help='Import an APLC schema-1 snapshot')
    imp.add_argument('snapshot',type=Path); imp.add_argument('--output',type=Path,required=True)
    imp.add_argument('--frame-id',default='map')
    val = commands.add_parser('validate'); val.add_argument('map',type=Path)
    gz = commands.add_parser('gazebo'); gz.add_argument('map',type=Path)
    gz.add_argument('--output',type=Path,required=True); gz.add_argument('--name',default='aplc_rooms')
    gz.add_argument('--plane-thickness',type=float,default=0.02)
    lv = commands.add_parser('levels', help='List floor levels (FLOOR anchors clustered by height)')
    lv.add_argument('map',type=Path)
    occ = commands.add_parser('occupancy', help='Export a Nav2 map_server occupancy grid for one level')
    occ.add_argument('map',type=Path); occ.add_argument('--output',type=Path,required=True)
    occ.add_argument('--level',type=int,help='level index from `levels` (default: nearest z=0)')
    occ.add_argument('--resolution',type=float,default=0.05)
    occ.add_argument('--min-height',type=float,default=0.05,help='obstacle band start above the floor (m)')
    occ.add_argument('--max-height',type=float,default=1.0,help='obstacle band end above the floor (m)')
    occ.add_argument('--margin',type=float,default=0.5)
    occ.add_argument('--door-depth',type=float,default=0.3,help='depth carved free through walls at doors (m)')
    rg = commands.add_parser('route-graph', help='Export a nav2_route GeoJSON graph for one level')
    rg.add_argument('map',type=Path); rg.add_argument('--output',type=Path,required=True)
    rg.add_argument('--level',type=int,help='level index from `levels` (default: nearest z=0)')
    rg.add_argument('--door-offset',type=float,default=0.5,help='distance of door nodes from the doorway (m)')
    args = parser.parse_args()
    try:
        if args.command == 'import-quest':
            data = convert_snapshot(json.loads(args.snapshot.read_text()),args.frame_id)
            write_map(data,args.output)
        elif args.command == 'validate': data = load_map(args.map)
        elif args.command in ('levels','occupancy','route-graph'):
            return navigation(args)
        else:
            result = export(args.map,args.output,args.name,args.plane_thickness)
            print(f"Exported {len(result['anchors'])} meshes from {result['source_room_count']} rooms")
            for w in result['warnings']: print('Review:',w)
            return
        print(f"Map {data['map_id']}: {len(data['rooms'])} rooms, {len(data['anchors'])} anchors; frame={data['frame_id']}; meters")
    except (ValueError,KeyError,TypeError,OSError,IndexError) as exc:
        parser.exit(1,f'Conversion failed: {exc}\n')


def navigation(args):
    data = load_map(args.map)
    levels = nav.floor_levels(data)
    if args.command == 'levels':
        for lv in levels:
            print(f"level {lv['index']}: z={lv['z']:+.2f} m, {len(lv['room_uuids'])} rooms, "
                  f"floor area {lv['area']:.1f} m^2, {len(nav.doors(data,lv))} doors")
        return
    level = nav.select_level(levels,args.level)
    if args.command == 'occupancy':
        grid,stats = nav.occupancy(data,level,args.resolution,args.min_height,args.max_height,
                                   args.margin,args.door_depth)
        path = nav.write_occupancy(grid,args.output,level)
        print(f"Level {level['index']} (z={level['z']:+.2f} m): {grid.w}x{grid.h} cells at {grid.res} m, "
              f"{stats['segments']} walls, {stats['polygons']} solid shapes, {stats['doors']} doors carved -> {path}")
    else:
        geojson,warnings = nav.route_graph(data,level,args.door_offset)
        nav.write_route_graph(geojson,args.output)
        n = sum(f['geometry']['type']=='Point' for f in geojson['features'])
        print(f"Level {level['index']} (z={level['z']:+.2f} m): {n} nodes, {len(geojson['features'])-n} edges -> {args.output}")
        for w in warnings: print('Review:',w)


if __name__ == '__main__': main()
