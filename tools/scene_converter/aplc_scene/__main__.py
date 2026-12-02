import argparse
import json
from pathlib import Path
from .map import convert_snapshot, load_map, write_map
from .gazebo import export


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
    occupancy = commands.add_parser('occupancy', help='Export one Nav2 occupancy map per floor')
    occupancy.add_argument('map', type=Path, help='Portable APLC scene')
    occupancy.add_argument('--output', type=Path, required=True, help='New output directory')
    occupancy.add_argument('--overrides', type=Path, help='Site-specific floor, passage, and blocked-region overrides')
    occupancy.add_argument('--resolution', type=float, default=0.05, help='Grid resolution in meters per cell')
    occupancy.add_argument('--floor-tolerance', type=float, default=0.30, help='Maximum floor elevation difference in meters')
    occupancy.add_argument('--min-passage-width', type=float, default=0.60, help='Minimum clear passage width in meters')
    occupancy.add_argument('--max-gap', type=float, default=0.30, help='Maximum gap across a captured opening in meters')
    args = parser.parse_args()
    try:
        if args.command == 'import-quest':
            data = convert_snapshot(json.loads(args.snapshot.read_text()),args.frame_id)
            write_map(data,args.output)
        elif args.command == 'validate': data = load_map(args.map)
        elif args.command == 'occupancy':
            try:
                from .floorplan import Settings
                from .occupancy import export as export_occupancy
            except ImportError as exc:
                if exc.name not in {'shapely', 'numpy'}:
                    raise
                raise ValueError("Install the occupancy dependencies with pip install '.[floorplan]'") from exc
            manifest = export_occupancy(
                args.map, args.output, resolution=args.resolution, overrides=args.overrides,
                settings=Settings(args.floor_tolerance, args.min_passage_width, args.max_gap),
            )
            print(f"Exported {len(manifest['floors'])} floor map(s) to {args.output}")
            for warning in manifest['warnings']:
                print('Review:', warning)
            return
        else:
            result = export(args.map,args.output,args.name,args.plane_thickness)
            print(f"Exported {len(result['anchors'])} meshes from {result['source_room_count']} rooms")
            for w in result['warnings']: print('Review:',w)
            return
        print(f"Map {data['map_id']}: {len(data['rooms'])} rooms, {len(data['anchors'])} anchors; frame={data['frame_id']}; meters")
    except (ValueError,KeyError,TypeError,OSError,IndexError) as exc:
        parser.exit(1,f'Conversion failed: {exc}\n')


if __name__ == '__main__': main()
