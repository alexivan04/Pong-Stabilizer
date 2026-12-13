import sys
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as Seq
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopoDS import TopoDS
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
import pickle, re, os
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(sys.argv[1]); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a = TDataStd_Name(); return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"
parts={}
def walk(label, loc, path):
    if st.IsAssembly_s(label):
        c=Seq(); st.GetComponents_s(label,c)
        for i in range(1,c.Length()+1):
            cc=c.Value(i); ref=TDF_Label(); st.GetReferredShape_s(cc,ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(cc)), path+[name(cc)])
    else:
        parts["/".join(path)] = st.GetShape_s(label).Moved(loc)
f=Seq(); st.GetFreeShapes(f); walk(f.Value(1), TopLoc_Location(), [])
holes={}
for k,sh in parts.items():
    hs=[]
    e=TopExp_Explorer(sh,TopAbs_FACE)
    while e.More():
        s=BRepAdaptor_Surface(TopoDS.Face(e.Current()))
        if s.GetType()==GeomAbs_Cylinder:
            c=s.Cylinder(); a=c.Axis(); p=a.Location(); d=a.Direction()
            hs.append((round(c.Radius(),2),(p.X(),p.Y(),p.Z()),(d.X(),d.Y(),d.Z())))
        e.Next()
    holes[k]=hs
# export meshes for every part
os.makedirs("meshes_raw",exist_ok=True)
for k,sh in parts.items():
    BRepMesh_IncrementalMesh(sh,0.3,False,0.5,True)
    w=StlAPI_Writer(); w.ASCIIMode=False
    fn=re.sub(r'[^A-Za-z0-9_]+','_',k)+".stl"
    w.Write(sh,"meshes_raw/"+fn)
pickle.dump(holes,open("holes.pkl","wb"))
print(len(parts))
