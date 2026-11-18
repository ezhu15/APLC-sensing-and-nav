#!/usr/bin/env python3
"""Remove the ceilings from a model exported by tools/scene_converter.

The converter exports every anchor of the Quest scene, ceilings included, so the
rooms are closed boxes and the robot can't be seen from above in Gazebo. This
removes every anchor labelled CEILING from the exported model, visual and
collision alike: its <link> in model.sdf, its mesh file and its anchors.json
entry. Walls and floors stay. Running it again changes nothing.

    python3 src/aplc_gazebo/scripts/remove_ceilings.py src/aplc_gazebo/models/aplc_rooms

Run it after each re-export (see the header of worlds/quest_20261104.sdf).
"""

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

LABEL = 'CEILING'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('model_dir', type=Path, help='exported model folder (contains model.sdf and anchors.json)')
    args = parser.parse_args()

    anchors_path = args.model_dir / 'anchors.json'
    sdf_path = args.model_dir / 'model.sdf'
    anchors = json.loads(anchors_path.read_text())
    ceilings = {a['name'] for a in anchors['anchors'] if LABEL in a['labels']}

    tree = ET.parse(sdf_path)
    model = tree.getroot().find('model')
    links = [link for link in model.findall('link') if link.get('name') in ceilings]
    for link in links:
        model.remove(link)
    ET.indent(tree, space='  ')
    tree.write(sdf_path, encoding='utf-8', xml_declaration=True)

    meshes = 0
    for name in ceilings:
        mesh = args.model_dir / 'meshes' / f'{name}.obj'
        if mesh.exists():
            mesh.unlink()
            meshes += 1

    anchors['anchors'] = [a for a in anchors['anchors'] if a['name'] not in ceilings]
    removed = sorted(set(anchors.get('removed_labels', [])) | {LABEL})
    anchors['removed_labels'] = removed
    note = 'Ceilings (CEILING anchors) removed by src/aplc_gazebo/scripts/remove_ceilings.py.'
    if note not in anchors['warnings']:
        anchors['warnings'].append(note)
    anchors_path.write_text(json.dumps(anchors, indent=2) + '\n')

    print(f'removed {len(links)} ceiling links and {meshes} meshes from {args.model_dir}')


if __name__ == '__main__':
    main()
