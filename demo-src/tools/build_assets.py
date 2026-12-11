#!/usr/bin/env python3
"""Build the web assets for the demo from MuJoCo Menagerie.

usage: build_assets.py <mujoco_menagerie dir> <site dir>

For each robot it simplifies the visual meshes, packs every mesh into one meshes.json
(file name -> base64 of a binary STL) and copies the model XML and licence beside it.
Designated collision meshes are not simplified. All meshes are repackaged as binary STL, and the
demo applies further simulation settings at load time (see THIRD_PARTY.md).
"""
import base64, json, os, re, shutil, sys
import trimesh, fast_simplification

men, site = sys.argv[1], sys.argv[2]

def pack(robot_dir, xml_name, out_name, budget, keep=lambda f, n: False):
    src = os.path.join(men, robot_dir)
    xml = open(os.path.join(src, xml_name)).read()
    files = re.findall(r'file="([^"]+)"', xml)
    meshes = {f: trimesh.load(os.path.join(src, 'assets', f), force='mesh', process=False) for f in files}
    total = sum(len(m.faces) for m in meshes.values())
    out, renamed = {}, {}
    for f, m in meshes.items():
        n = len(m.faces)
        m = trimesh.Trimesh(m.vertices, m.faces, process=True)
        target = int(max(400, n * budget / total))
        if keep(f, n) or n <= target:
            v, faces = m.vertices, m.faces
        else:
            v, faces = fast_simplification.simplify(m.vertices, m.faces, target_count=target)
        name = f if f.endswith('.stl') else f[:-4] + '_o.stl'
        assert name not in out, name
        renamed[f] = name
        out[name] = base64.b64encode(trimesh.Trimesh(v, faces, process=False).export(file_type='stl')).decode()

    def mesh_tag(match):
        tag = match[0]
        f = re.search(r'file="([^"]+)"', tag)[1]
        if 'name=' not in tag:   # MuJoCo names a mesh after its file; keep the original name
            tag = tag.replace('<mesh ', '<mesh name="%s" ' % f.rsplit('.', 1)[0])
        return tag.replace('file="%s"' % f, 'file="%s"' % renamed[f])

    dst = os.path.join(site, 'assets', out_name)
    os.makedirs(dst, exist_ok=True)
    open(os.path.join(dst, xml_name), 'w').write(re.sub(r'<mesh [^>]*>', mesh_tag, xml))
    json.dump(out, open(os.path.join(dst, 'meshes.json'), 'w'), separators=(',', ':'))
    shutil.copy(os.path.join(src, 'LICENSE'), os.path.join(dst, 'LICENSE.txt'))
    open(os.path.join(dst, 'NOTICE.txt'), 'w').write(
        'This directory holds a modified copy of the %s model from MuJoCo Menagerie\n'
        '(https://github.com/google-deepmind/mujoco_menagerie), under the licence in LICENSE.txt.\n\n'
        'Changes made for the ARP demo: visual meshes simplified and converted to binary STL;\n'
        'mesh files renamed and given explicit names in the XML; all meshes packed into meshes.json.\n'
        'Collision meshes are unchanged. Further changes are applied at load time by demo-src/core.js\n'
        '(see THIRD_PARTY.md).\n' % robot_dir)
    print(out_name, len(out), 'meshes,', round(os.path.getsize(os.path.join(dst, 'meshes.json')) / 1e6, 1), 'MB')

pack('unitree_z1', 'z1_gripper.xml', 'z1', 50000, keep=lambda f, n: '_col_' in f)
pack('franka_emika_panda', 'panda.xml', 'panda', 70000, keep=lambda f, n: f.endswith('.stl') or 'collision' in f)
