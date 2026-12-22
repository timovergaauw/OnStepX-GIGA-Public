import cadquery as c, math, zipfile, pathlib, xml.etree.ElementTree as E
P=pathlib.Path(__file__).parent
# Display coordinate system: glass at z=-7, PCB rear at z=0.
X,Y,W,H=-11,-7,128,94
cx,cy=X+W/2,Y+H/2

def box(x,y,z,w,h,d): return c.Workplane('XY').box(w,h,d,centered=False).translate((x,y,z))
def rr(w,h,d,z,r): return c.Workplane('XY').center(cx,cy).rect(w,h).extrude(d).edges('|Z').fillet(r).translate((0,0,z))
def cyl(x,y,z,r,h): return c.Workplane('XY').center(x,y).circle(r).extrude(h).translate((0,0,z))
# front frame: glass opening, PCB pocket, clamping lands on outer PCB margins
front=rr(W,H,6,-8,6).cut(box(3.55,8.97,-9,98.9,59.1,8)).cut(box(-.4,-.4,-1.7,106.8,80.8,2))
front=front.cut(box(77.5,73,-3,4,5,2))
# engraved label on front face
front=front.cut(c.Workplane("XY").text("OnStepX GIGA",4,.6,combine=False).rotate((0,0,0),(0,1,0),180).translate((53,75,-7.45)))
# rear shell from -2 to 42; back wall 4 mm
back=rr(W,H,44,-2,6).cut(rr(W-6,H-6,40,-2,3))
# four case screws outside PCB; front clearance and countersink, back insert bores
for x in [-5.5,111.5]:
 for y in [-1.5,81.5]:
  front=front.cut(cyl(x,y,-9,1.65,8)).cut(cyl(x,y,-8,3,2))
  back=back.union(cyl(x,y,-2,4.1,40)).cut(cyl(x,y,-2,1.9,3.4))
# PCB rear retaining pads, outside component zones at board corners; front frame holds PCB face
for x in [3,103]:
 for y in [4,76]:
  back=back.union(cyl(x,y,0.15,2.3,38))
# M6 captive nut, accessible from inside; 10.15 mm across flats
boss=box(43,-7,12,20,12,20)
back=back.union(boss)
def ycyl(x,y,z,r,length): return c.Workplane('XZ').center(x,z).circle(r).extrude(-length).translate((0,y,0))
back=back.cut(ycyl(53,-8,22,3.25,14))
# XZ plane extrudes toward negative Y; pocket opens at y=5
nut=c.Workplane("XZ").center(53,22).polygon(6,10.15/math.cos(math.pi/6)).extrude(5.1).translate((0,5,0))
back=back.cut(nut)
# GX20 bottom, nut clearance and wiring inside
back=back.cut(ycyl(93,-8,22,9.65,5))
# side USB access: original GIGA USB connector on left, accessible externally; cover screws
back=back.cut(box(-12,35,-1,6,23,16))
# USB-C / reset access combined service window on opposite side if needed; actual GIGA ports on left
back=back.cut(box(-12,19,-1,6,15,15))
# removable side cover for USB-A opening, overlaps; two screw tabs into side wall
cover=box(-46,32,-3,35,29,20).cut(box(-43,35,-1,33,23,16))
cover=cover.union(box(-14,29,-3,3,35,20).cut(box(-15,35,-1,5,23,16)))
# cover is optional blank, remove to use stick; mounting via M3 self tapping pilot in side wall
for y in [31.5,61.5]:
 def xcyl(x,y,z,r,l): return c.Workplane('YZ').center(y,z).circle(r).extrude(l).translate((x,0,0))
 cover=cover.cut(xcyl(-15,y,15.5,1.65,5));back=back.cut(xcyl(-12,y,15.5,1.25,4))
# antenna hole right wall
back=back.cut(c.Workplane('YZ').center(65,24).circle(3.25).extrude(6).translate((112,0,0)))
# mounting platform for LOLIN adhesive or cable ties, no unverified PCB hole locations
back=back.union(box(25,49,35,38,27,3))
# export and arrange on bed; front face down, rear outer face down, cover outer face down
parts={'Front':front,'Back':back,'USB-Cover':cover}
placed=[]
for n,p in parts.items():
 s=p.val();print(n,s.isValid(),len(s.Solids()),s.Volume());assert s.isValid() and len(s.Solids())==1
 c.exporters.export(p,str(P/(n+'.step')))
 if n=='Back': q=p.rotate((0,0,0),(1,0,0),180)
 elif n=='USB-Cover': q=p.rotate((0,0,0),(0,1,0),-90)
 else:q=p
 b=q.val().BoundingBox(); tx,ty={'Front':(10,10),'Back':(150,10),'USB-Cover':(10,120)}[n];q=q.translate((tx-b.xmin,ty-b.ymin,-b.zmin));placed.append(q.val());c.exporters.export(q,str(P/(n+'.stl')),tolerance=.05,angularTolerance=.1)
# standard 3MF mesh objects
ns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02'; E.register_namespace('',ns);tag=lambda s:'{'+ns+'}'+s
root=E.Element(tag('model'),unit='millimeter');res=E.SubElement(root,tag('resources'));build=E.SubElement(root,tag('build'))
for i,(n,s) in enumerate(zip(parts,placed),1):
 obj=E.SubElement(res,tag('object'),id=str(i),type='model',name=n);mesh=E.SubElement(obj,tag('mesh'));vs=E.SubElement(mesh,tag('vertices'));ts=E.SubElement(mesh,tag('triangles'));verts,tris=s.tessellate(.05,.1)
 # weld coincident vertices across CAD faces
 lookup={}; ids=[]
 for v in verts:
  k=tuple(round(a,6) for a in v.toTuple())
  if k not in lookup: lookup[k]=len(lookup);E.SubElement(vs,tag('vertex'),dict(zip('xyz',map(str,k))))
  ids.append(lookup[k])
 for t in tris:
  a,b,d=[ids[j] for j in t]
  if len({a,b,d})==3:E.SubElement(ts,tag('triangle'),v1=str(a),v2=str(b),v3=str(d))
 E.SubElement(build,tag('item'),objectid=str(i))
with zipfile.ZipFile(P/'K1-Max.3mf','w',zipfile.ZIP_DEFLATED) as z:
 z.writestr('3D/3dmodel.model',E.tostring(root,encoding='utf-8',xml_declaration=True));z.writestr('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>');z.writestr('_rels/.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
a=c.Assembly(name='Case');
for n,p in parts.items():a.add(p,name=n)
a.export(str(P/'Case-Assembly.step'))
