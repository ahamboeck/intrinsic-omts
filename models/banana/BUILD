load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "banana_filegroup",
    srcs = ["banana.glb"],
)

filegroup(
    name = "banana_cad_mesh",
    srcs = ["banana.glb"],
)

# Scanned meshes written by omts-bench export-workpiece as banana_scan_<name>.glb.
# They are git-ignored (see /.gitignore) and selected with
#   --//models/banana:mesh=//models/banana:banana_scan_<name>
[
    filegroup(
        name = f[:-4],
        srcs = [f],
    )
    for f in glob(
        ["banana_scan_*.glb"],
        allow_empty = True,
    )
]

label_flag(
    name = "mesh",
    build_setting_default = ":banana_cad_mesh",
)

filegroup(
    name = "banana_selected_mesh",
    srcs = [":mesh"],
)

genrule(
    name = "banana_sdf_selected",
    srcs = [
        "banana.sdf",
        ":mesh",
    ],
    outs = ["banana_selected.sdf"],
    cmd = "sed -e \"s|<uri>banana.glb</uri>|<uri>$$(basename $(location :mesh))</uri>|g\" $(location banana.sdf) > $@",
)

sdf_scene_object(
    name = "banana_scene_object",
    src = ":banana_selected.sdf",
    sdf_assets = [":banana_selected_mesh"],
)

intrinsic_scene_object(
    name = "banana",
    manifest = ":banana_manifest.textproto",
    scene_object = ":banana_scene_object",
)
