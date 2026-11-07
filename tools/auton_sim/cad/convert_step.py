#!/usr/bin/env python3
"""Local STEP/XDE -> colored GLB. Never changes the original CAD or firmware."""
import argparse
import hashlib
import json
from pathlib import Path
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString, TCollection_AsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_Tool
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
from OCP.collections import Sequence_TDF_Label, IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.RWGltf import RWGltf_CafWriter
from OCP.RWMesh import RWMesh_CoordinateSystem
from OCP.Message import Message_ProgressRange


def entry(label):
    s=TCollection_AsciiString();TDF_Tool.Entry_s(label,s);return s.ToCString()


def name(label):
    a=TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(),a) else entry(label)


def convert(source, output, deflection):
    output.parent.mkdir(parents=True,exist_ok=True)
    doc=TDocStd_Document(TCollection_ExtendedString('XCAF'))
    reader=STEPCAFControl_Reader();reader.SetColorMode(True);reader.SetNameMode(True);reader.SetLayerMode(True)
    print('Reading STEP/XDE...',flush=True)
    if reader.ReadFile(str(source))!=IFSelect_RetDone:raise RuntimeError('STEP read failed')
    if not reader.Transfer(doc):raise RuntimeError('STEP assembly transfer failed')
    tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots=Sequence_TDF_Label();tool.GetFreeShapes(roots)
    parts=[]

    def visit(label,parent_location,path):
        location=parent_location.Multiplied(tool.GetLocation_s(label))
        definition=TDF_Label()
        if not tool.GetReferredShape_s(label,definition):definition=label
        components=Sequence_TDF_Label()
        path=path+[name(label)]
        if tool.GetComponents_s(definition,components):
            for c in components:visit(c,location,path)
        else:
            shape=tool.GetShape_s(definition).Moved(location)
            box=Bnd_Box();BRepBndLib.AddOptimal_s(shape,box,False,False)
            lo,hi=box.CornerMin(),box.CornerMax()
            parts.append({'id':entry(label),'definition':entry(definition),'name':name(definition),
                          'path':path,'boundsMm':[lo.X(),lo.Y(),lo.Z(),hi.X(),hi.Y(),hi.Z()]})

    for root in roots:visit(root,TopLoc_Location(),[])
    output.with_suffix('.parts.json').write_text(json.dumps({'parts':parts,'status':'meshing'},indent=2))
    print(f'{len(parts)} placed leaf instances. Meshing at {deflection} mm...',flush=True)
    for i,root in enumerate(roots):
        mesher=BRepMesh_IncrementalMesh(tool.GetShape_s(root),deflection,False,.35,True)
        if not mesher.IsDone():raise RuntimeError(f'Meshing root {i} failed')
    print('Writing colored assembly GLB...',flush=True)
    writer=RWGltf_CafWriter(TCollection_AsciiString(str(output)),True)
    writer.SetMergeFaces(True)
    converter=writer.ChangeCoordinateSystemConverter()
    converter.SetInputLengthUnit(.001) # OCCT STEP reader transfers into millimeters.
    converter.SetOutputLengthUnit(1.) # glTF meters.
    converter.SetInputCoordinateSystem(RWMesh_CoordinateSystem.RWMesh_CoordinateSystem_Zup)
    converter.SetOutputCoordinateSystem(RWMesh_CoordinateSystem.RWMesh_CoordinateSystem_Yup)
    info=IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString()
    if not writer.Perform(doc,info,Message_ProgressRange()):raise RuntimeError('GLB export failed')
    metadata={'sourceName':source.name,'sourceSha256':hashlib.file_digest(source.open('rb'),'sha256').hexdigest(),
              'converter':'Open Cascade XDE via cadquery-ocp 8.0.1.1.0',
              'cadUnits':'mm after STEP import','glbUnits':'meters','glbBasis':'standard Y-up; rotate +90deg about X to recover CAD axes',
              'deflectionMm':deflection,'parts':parts}
    output.with_suffix('.parts.json').write_text(json.dumps(metadata,indent=2))
    print(f'Wrote {output} ({output.stat().st_size/1e6:.1f} MB)',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--deflection-mm',type=float,default=.35);a=p.parse_args()
    convert(a.source.resolve(),a.output.resolve(),a.deflection_mm)
