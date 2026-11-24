# klayout -zz -r klayout_render.py -rd gds=<in.gds> -rd lyp=<layers.lyp> -rd out=<out.png> [-rd w=2400] [-rd hide_fill=1]
# Renders a GDS to PNG (OWNER: Opus). Runs inside the OpenLane docker image.
import pya
w = int(globals().get("w", "2400"))
lv = pya.LayoutView()
lv.load_layout(gds, 0)
if globals().get("lyp"):
    lv.load_layer_props(lyp)
lv.set_config("background-color", "#ffffff")
lv.set_config("grid-visible", "false")
lv.set_config("text-visible", "false")
lv.max_hier()
if globals().get("hide_fill") == "1":
    it = lv.begin_layers()
    while not it.at_end():
        p = it.current()
        if "fill" in p.name.lower() or "decap" in p.name.lower():
            p.visible = False
            lv.set_layer_properties(it, p)
        it.next()
lv.zoom_fit()
bb = lv.active_cellview().cell.dbbox()
h = int(w * bb.height() / bb.width()) if bb.width() else w
lv.save_image(out, w, h)
print("saved", out, w, h)
