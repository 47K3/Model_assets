"""Write a faceted AP203 STEP from the recovered closed mesh.

This intentionally preserves native display triangles, not analytic cylinders.
It is for exchange/inspection, not a replacement for the editable SolidWorks CAD.
"""
from pathlib import Path
import json
import numpy as np
import trimesh
ROOT=Path(__file__).resolve().parents[1]/'archived_parts/round_connector'

def export(mesh, filename):
    rows=[]
    def add(value):
        rows.append(f'#{len(rows)+1}={value};')
        return f'#{len(rows)}'
    def number(x):
        s=f'{float(x):.12g}'.upper()
        return s if '.' in s or 'E' in s else s+'.'
    points=[add("CARTESIAN_POINT('',("+','.join(number(x) for x in v)+'))') for v in mesh.vertices*1000]
    faces=[]
    for face in mesh.faces:
        loop=add("POLY_LOOP('',("+','.join(points[i] for i in face)+'))')
        bound=add(f"FACE_OUTER_BOUND('',{loop},.T.)")
        a,b,c=mesh.vertices[face]
        reference=(b-a)/np.linalg.norm(b-a)
        normal=np.cross(b-a,c-a);normal/=np.linalg.norm(normal)
        direction=add("DIRECTION('',("+','.join(number(x) for x in normal)+'))')
        ref=add("DIRECTION('',("+','.join(number(x) for x in reference)+'))')
        placement=add(f"AXIS2_PLACEMENT_3D('',{points[face[0]]},{direction},{ref})")
        plane=add(f"PLANE('',{placement})")
        faces.append(add(f"FACE_SURFACE('',({bound}),{plane},.T.)"))
    shell=add("CLOSED_SHELL('',("+','.join(faces)+'))')
    brep=add(f"FACETED_BREP('native_display_tessellation_NOT_analytic',{shell})")
    length=add('(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))')
    angle=add('(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))')
    solid=add('(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())')
    ctx=add(f"(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT(({length},{angle},{solid})) REPRESENTATION_CONTEXT('',''))")
    representation=add(f"FACETED_BREP_SHAPE_REPRESENTATION('connector_faceted',({brep}),{ctx})")
    app=add("APPLICATION_CONTEXT('configuration controlled 3d designs of mechanical parts and assemblies')")
    add(f"APPLICATION_PROTOCOL_DEFINITION('international standard','config_control_design',1994,{app})")
    pc=add(f"PRODUCT_CONTEXT('',{app},'mechanical')")
    product=add(f"PRODUCT('connector','connector_faceted','native tessellation, not analytic',({pc}))")
    formation=add(f"PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',{product},.NOT_KNOWN.)")
    dc=add(f"PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')")
    pd=add(f"PRODUCT_DEFINITION('design','',{formation},{dc})")
    shape=add(f"PRODUCT_DEFINITION_SHAPE('','',{pd})")
    add(f'SHAPE_DEFINITION_REPRESENTATION({shape},{representation})')
    header="ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('FACETED DISPLAY MESH - NOT ANALYTIC CAD'),'2;1');\nFILE_NAME('connector_faceted.step','2026-11-03T00:00:00',(''),(''),'local converter','nero_d435_assets','');\nFILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));\nENDSEC;\nDATA;\n"
    filename.write_text(header+'\n'.join(rows)+'\nENDSEC;\nEND-ISO-10303-21;\n')

if __name__=='__main__':
    m=trimesh.load(ROOT/'meshes/visual/connector_native.stl',force='mesh')
    export(m,ROOT/'cad/connector_faceted.step')
    import gmsh
    gmsh.initialize();gmsh.option.setNumber('General.Terminal',0)
    try:
        gmsh.open(str(ROOT/'cad/connector_faceted.step'));gmsh.model.occ.synchronize()
        volume=sum(gmsh.model.occ.getMass(3,t) for _,t in gmsh.model.getEntities(3))*1e-9
        gmsh.model.mesh.generate(2)
        report={'status':'PASS','representation':'FACETED_BREP from native display triangles',
                'units':'STEP millimeter; STL meter','volumes':len(gmsh.model.getEntities(3)),
                'surface_mesh_generated':True,'volume_m3':volume,
                'relative_volume_error_vs_stl':abs(volume-m.volume)/m.volume,
                'analytic_editable_cad':False}
        assert report['volumes']==1 and report['relative_volume_error_vs_stl']<1e-6
        (ROOT/'validation/faceted_step_validation.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report))
    finally:gmsh.finalize()
