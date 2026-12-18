#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""Apply the rm-map-tools 2026-12-17 Outpost fixes to a fresh copy of a field.

Use the Python environment and modules from rm-map-tools commit 41b4abb.
The archived 2026 field also needs the original, unsimplified donor package.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2) + '\n')


def restore_bars(root, manifest, tools, donor):
    from gltf_scene import read_glb, write_glb
    from semantic_reconstruction import add_reconstruction

    entry = manifest['assets']['outpost']
    visual = root / 'outpost.glb'
    sidecar = root / 'articulation.json'
    rules = tools / 'rules/semantics-legacy-field.json'
    if (digest(visual) != entry['visual_sha256']
            or entry['visual_sha256'] != '4ff3c93cdbd3695e883d8d29f631114ae38c5220a63c45edc97f67fb02d2d582'
            or digest(sidecar) != manifest['articulation']['sha256']
            or digest(rules) != '47eeb7467250abc06fac5a90da1020077f91355adaab11acc33fe9cf252a907c'):
        raise ValueError('expected rm2026-final and the December 17 reconstruction rules')
    data = json.loads(sidecar.read_text())
    binding = data['assets']['outpost']['files']['visual']
    additions = json.loads(rules.read_text())['assets']['outpost']['geometry_additions']
    doc, binary = read_glb(visual)
    first = len(doc['nodes'])
    doc, binary, resolved = add_reconstruction(doc, binary, {'geometry_additions': additions}, donor)
    added = 0
    for index, record in enumerate(resolved['nodes'], first):
        node = doc['nodes'][index]
        metadata = record['metadata']
        node['extras']['rm'] = metadata
        binding['nodes'].append({'id': metadata['id'], 'node': index, 'metadata': metadata})
        binding['collision_exclusions'].append({'node': index})
        for primitive in doc['meshes'][node['mesh']]['primitives']:
            added += doc['accessors'][primitive['indices']]['count'] // 3
    if len(resolved['nodes']) != 3 or added != 660:
        raise ValueError('expected three visual bar pairs')
    write_glb(visual, doc, binary)
    entry['visual_bytes'] = visual.stat().st_size
    entry['triangles'] += added
    entry['bar_reconstruction'] = {'rules_sha256': digest(rules), 'added_triangles': added}
    entry['visual_sha256'] = binding['sha256'] = digest(visual)
    write_json(sidecar, data)
    manifest['articulation']['sha256'] = digest(sidecar)


def align_outpost(root, manifest):
    from articulated_scene import load_asset, semantic_assets
    from gltf_scene import local_matrix, read_glb, write_glb

    def load():
        return load_asset(*next(item for item in semantic_assets(root) if item[1] == 'outpost'))

    original = load()
    correction = np.array(original['semantic_context']['geometry_to_asset'])
    if np.allclose(correction, np.eye(4)):
        raise ValueError('Outpost already uses its own placement')
    entry = manifest['assets']['outpost']
    for kind, (doc, binary) in original['documents'].items():
        nodes = doc['nodes']
        joint, = original['semantics']['files'][kind]['joints']
        origin = joint['origin_node']
        pivot = local_matrix(nodes[origin])
        # The joint is already asset-local. Undo the extra placement on the
        # fixed groups and on the rotor children, keeping their pivot offset.
        root_node, = doc['scenes'][doc.get('scene', 0)]['nodes']
        for index in nodes[root_node]['children']:
            if index != origin:
                np.testing.assert_allclose(correction @ local_matrix(nodes[index]), np.eye(4), atol=1e-9)
                del nodes[index]['matrix']
        for index in nodes[joint['motion_node']]['children']:
            np.testing.assert_allclose(correction @ pivot @ local_matrix(nodes[index]), np.eye(4), atol=1e-9)
            nodes[index]['matrix'] = np.linalg.inv(pivot).flatten(order='F').tolist()
        path = root / entry[kind]
        write_glb(path, doc, binary)
        entry[kind + '_sha256'] = digest(path)
    write_json(root / 'manifest.json', manifest)
    updated = load()
    np.testing.assert_allclose(updated['semantic_context']['geometry_to_asset'], np.eye(4))
    for kind, meshes in original['geometry'].items():
        for old, new in zip(meshes, updated['geometry'][kind], strict=True):
            np.testing.assert_allclose(new['points'], old['points'], atol=1e-9, rtol=0)

    # The two whole-body reference meshes store the placement in their vertices.
    record = root / 'whole-entity-collision-build.json'
    if digest(record) != '128f44b33a5313d2ae2368030567728f7e548c195965c6807a2bfb8f5a3e91d8':
        raise ValueError('unexpected whole-entity bake inventory')
    report = json.loads(record.read_text())
    for part in ('fixed', 'rotor'):
        bake = report['outpost'][part]
        name = 'collision-bakes/' + bake['file']
        path = root / name
        if digest(path) != bake['sha256']:
            raise ValueError(f'unexpected bake: {name}')
        doc, binary = read_glb(path)
        node, = doc['nodes']
        node['matrix'] = correction.flatten(order='F').tolist()
        write_glb(path, doc, binary)
        report['files'][name] = bake['sha256'] = digest(path)
    report['outpost']['frame_update'] = 'scripts/update-outposts.py using rm-map-tools 41b4abb'
    write_json(record, report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-tools', type=Path, required=True)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--donor', type=Path, help='Original rm2026-field for the archived package')
    args = parser.parse_args()
    if args.output.exists() or args.output.resolve().is_relative_to(args.input.resolve()):
        parser.error('use a new output directory outside the input')
    sys.path.insert(0, str(args.map_tools / 'python'))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temp:
        root = Path(temp) / 'field'
        shutil.copytree(args.input, root)
        manifest = json.loads((root / 'manifest.json').read_text())
        if 'rmuc2027_bindings' in manifest:
            align_outpost(root, manifest)
        elif args.donor:
            restore_bars(root, manifest, args.map_tools, args.donor)
            write_json(root / 'manifest.json', manifest)
            subprocess.run(
                [sys.executable, Path(__file__).with_name('generate-minimap.py'),
                 '--map-tools', args.map_tools, '--cad-assets', root],
                check=True, stdout=subprocess.DEVNULL,
            )
        else:
            parser.error('the 2026 archive requires --donor')
        root.rename(args.output)
    print(args.output.resolve())


if __name__ == '__main__':
    main()
