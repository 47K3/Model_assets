"""Split local V-HACD output and inflate each convex part by 0.25 mm."""
from pathlib import Path
import argparse,json
import numpy as np
import trimesh
from scipy.spatial import ConvexHull,HalfspaceIntersection
ROOT=Path(__file__).resolve().parents[1]
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--gripper',action='store_true');args=parser.parse_args()
    stem='gripper_base' if args.gripper else 'reference_mount'
    vertices=[];groups=[];current=[]
    for line in (ROOT/f'meshes/collision/{stem}_vhacd.obj').read_text().splitlines():
        parts=line.split()
        if not parts:continue
        if parts[0]=='v':vertices.append([float(x) for x in parts[1:4]])
        elif parts[0]=='o':
            if current:groups.append(current);current=[]
        elif parts[0]=='f':current.append([int(x.split('/')[0])-1 for x in parts[1:4]])
    if current:groups.append(current)
    vertices=np.asarray(vertices);files=[];hulls=[];padding=.0001 if args.gripper else .00025
    for i,faces in enumerate(groups):
        points=vertices[np.unique(faces)];ch=ConvexHull(points)
        planes=ch.equations.copy();planes[:,-1]-=padding
        expanded=HalfspaceIntersection(planes,points.mean(0)).intersections
        mesh=trimesh.convex.convex_hull(expanded)
        file=f'meshes/collision/{"gripper_base" if args.gripper else "mount"}_part_{i:02d}.stl';mesh.export(ROOT/file);files.append(file);hulls.append(mesh)
    config=json.loads((ROOT/'assembly_input.json').read_text());config['gripper_base_collision_meshes' if args.gripper else 'collision_meshes']=files
    (ROOT/'assembly_input.json').write_text(json.dumps(config,indent=2)+'\n')
    # Check that sampled visual vertices lie inside the union of convex pieces.
    visual=trimesh.load(ROOT/('meshes/source/robot/agx_gripper/meshes/gripper_base.stl' if args.gripper else 'meshes/visual/nero_d435_mount.stl'),force='mesh')
    points=visual.vertices;inside=np.zeros(len(points),dtype=bool)
    for hull in hulls:
        planes=ConvexHull(hull.vertices).equations
        inside|=np.all(points@planes[:,:3].T+planes[:,3]<=1e-7,axis=1)
    report={'method':'V-HACD v2.2 in existing local PyBullet; per-part convex inflation',
            'voxel_resolution':800000 if args.gripper else 400000,
            'convex_parts':len(files),'padding_m':padding,'visual_vertex_coverage':float(inside.mean()),
            'covered_vertices':int(inside.sum()),'visual_vertices':len(points),
            'collision_files':files,'note':'Approximate conservative contact geometry, small screw holes may be filled.'}
    (ROOT/f'validation/{"gripper" if args.gripper else "mount"}_collision_decomposition.json').write_text(json.dumps(report,indent=2)+'\n')
    assert inside.all(),'Some visual vertices are outside all collision parts; increase padding or resolution before use'
    print(json.dumps(report))
if __name__=='__main__':main()
