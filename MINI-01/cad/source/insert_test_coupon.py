import cadquery as cq
# insert test coupon: M2 holes 3.0/3.2/3.4 (depth 4.5), M3 holes 3.8/4.0/4.2 (depth 6.2), labels engraved
W, D, H = 62.0, 16.0, 8.0
c = cq.Workplane("XY").box(W, D, H, centered=(True, True, False)).edges("|Z").fillet(2)
xs = [-25, -16, -7, 4, 14.5, 25]
holes = [(3.0, 4.5), (3.2, 4.5), (3.4, 4.5), (3.8, 6.2), (4.0, 6.2), (4.2, 6.2)]
labels = ["3.0", "3.2", "3.4", "3.8", "4.0", "4.2"]
for x, (d, dep), t in zip(xs, holes, labels):
    c = c.cut(cq.Workplane("XY").workplane(offset=H - dep).center(x, 2.5).circle(d / 2).extrude(dep + 1))
    try:
        txt = cq.Workplane("XY").workplane(offset=H - 0.6).center(x, -5.0).text(t, 3.2, 1.0, combine=False)
        c = c.cut(txt)
    except Exception as e:
        print("text skipped", e)
c = c.cut(cq.Workplane("XY").workplane(offset=H - 0.6).center(-11, 6.8).rect(22, 0.6).extrude(1))   # line over M2 group
cq.exporters.export(c, "insert_test_coupon.stl")
cq.exporters.export(c, "insert_test_coupon.step")
print("ok", c.val().Volume())
