"""Recover the native CAD display tessellation locally. Not an exact STEP export.

cadmpeg must already be installed; source_cad is preserved byte for byte.
Outputs are in meters. The CADIR retains the original millimeter coordinates.
"""
from pathlib import Path
import argparse, hashlib, json, subprocess
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[1]/'archived_parts/round_connector'
def recover(cadir):
    data=json.loads(cadir.read_text())
    if data['units']['length'] != 'millimeter':
        raise ValueError('Unexpected CAD unit; no implicit unit guessing')
    points=[]
    for tess in data['model']['tessellations']:
        if tess['mesh']['kind'] != 'shaded_strips':
            raise ValueError('Unsupported native tessellation')
        for strip in tess['mesh']['strips']:
            xyz=np.array([[v['position'][k] for k in 'xyz'] for v in strip])*.001
            normals=np.array([[v['normal'][k] for k in 'xyz'] for v in strip])
            for i in range(len(xyz)-2):
                ids=np.array([i,i+1,i+2])
                triangle=xyz[ids]
                cross=np.cross(triangle[1]-triangle[0],triangle[2]-triangle[0])
                if np.linalg.norm(cross)<1e-15:continue
                if cross@normals[ids].mean(0)<0:triangle=triangle[[0,2,1]]
                points.append(triangle)
    points=np.asarray(points)
    mesh=trimesh.Trimesh(points.reshape(-1,3),np.arange(len(points)*3).reshape(-1,3),process=False)
    mesh.merge_vertices(digits_vertex=7)
    mesh.remove_unreferenced_vertices()
    if not mesh.is_watertight or not mesh.is_winding_consistent or mesh.volume<=0:
        raise ValueError('Native mesh is not a closed, outward oriented solid')
    return mesh

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--cadmpeg',type=Path)
    args=parser.parse_args()
    if args.cadmpeg:
        subprocess.run([str(args.cadmpeg),'convert',str(ROOT/'source_cad/connector.SLDPRT'),
                        '-f','cadir','-o',str(ROOT/'cad/connector.cadir.json'),
                        '--report',str(ROOT/'validation/sldprt_to_ir_report.json')],check=True)
    mesh=recover(ROOT/'cad/connector.cadir.json')
    for suffix in ['stl','obj','glb']:
        mesh.export(ROOT/f'meshes/visual/connector_native.{suffix}')
    hull=mesh.convex_hull
    hull.export(ROOT/'meshes/collision/connector_conservative_hull.stl')
    report={'source':'native SLDPRT embedded display tessellation; no inferred dimensions',
            'units':'meter','triangles':len(mesh.faces),'bounds_m':mesh.bounds.tolist(),
            'watertight':bool(mesh.is_watertight),'winding_consistent':bool(mesh.is_winding_consistent),
            'signed_volume_m3':float(mesh.volume),'components':len(mesh.split()),
            'step_export':'separate BREP conversion has NOT passed meshing validation',
            'collision':'convex envelope fills holes and recesses; conservative simulation proxy',
            'sha256_source':hashlib.sha256((ROOT/'source_cad/connector.SLDPRT').read_bytes()).hexdigest()}
    (ROOT/'validation/native_mesh_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
