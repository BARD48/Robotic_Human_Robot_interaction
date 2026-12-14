"""Rewrite an ONNX model so OpenCV 4.2's importer can read it: Slice inputs -> attributes.

  python3 tools/onnx_legacy_slice.py face_detection_yunet_2022mar.onnx face_detection_yunet_2022mar_cv42.onnx

OpenCV 4.2 reads Slice only in the opset-9 form (starts/ends/axes as attributes); YuNet 2022mar
stores them as constant inputs (opset 10+). Values are moved, nothing else changes.
"""
import sys
from collections import Counter
import onnx
from onnx import numpy_helper, helper

src, dst = sys.argv[1], sys.argv[2]
m = onnx.load(src)
g = m.graph
print("opset:", [(o.domain, o.version) for o in m.opset_import])
print("ops:", dict(Counter(n.op_type for n in g.node)))
print("inputs:", [(i.name, [d.dim_value or d.dim_param for d in i.type.tensor_type.shape.dim]) for i in g.input if i.name not in {x.name for x in g.initializer}])
print("outputs:", [(o.name, [d.dim_value or d.dim_param for d in o.type.tensor_type.shape.dim]) for o in g.output])
inits = {i.name: numpy_helper.to_array(i) for i in g.initializer}
consts = {n.output[0]: numpy_helper.to_array(n.attribute[0].t) for n in g.node if n.op_type == "Constant"}
val = lambda name: inits.get(name, consts.get(name))
changed = 0
for n in g.node:
    if n.op_type == "Slice" and len(n.input) > 1:
        ins = list(n.input) + [""] * (5 - len(n.input))
        starts, ends = val(ins[1]), val(ins[2])
        axes = val(ins[3]) if ins[3] else None
        steps = val(ins[4]) if ins[4] else None
        if starts is None or ends is None or (steps is not None and any(int(s) != 1 for s in steps)):
            sys.exit(f"cannot convert Slice {n.name}")
        del n.input[1:]
        n.attribute.extend([helper.make_attribute("starts", [int(v) for v in starts]),
                            helper.make_attribute("ends", [int(min(v, 2**31 - 1)) for v in ends])])
        if axes is not None:
            n.attribute.append(helper.make_attribute("axes", [int(v) for v in axes]))
        changed += 1
used = {i for n in g.node for i in n.input}
keep = [i for i in g.initializer if i.name in used]
del g.initializer[:]; g.initializer.extend(keep)
empty = [i.name for i in g.initializer if numpy_helper.to_array(i).size == 0]
print("empty initializers:", empty)
onnx.save(m, dst)
print(f"converted {changed} Slice node(s) -> {dst}")
