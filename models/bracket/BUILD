load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "bracket_filegroup",
    srcs = ["bracket.glb"],
)

filegroup(
    name = "bracket_cad_mesh",
    srcs = ["bracket.glb"],
)

# Scanned meshes written by omts-bench export-workpiece as bracket_scan_<name>.glb.
# They are git-ignored (see /.gitignore) and selected with
#   --//models/bracket:mesh=//models/bracket:bracket_scan_<name>
[
    filegroup(
        name = f[:-4],
        srcs = [f],
    )
    for f in glob(
        ["bracket_scan_*.glb"],
        allow_empty = True,
    )
]

label_flag(
    name = "mesh",
    build_setting_default = ":bracket_cad_mesh",
)

filegroup(
    name = "bracket_selected_mesh",
    srcs = [":mesh"],
)

genrule(
    name = "bracket_sdf_selected",
    srcs = [
        "bracket.sdf",
        ":mesh",
    ],
    outs = ["bracket_selected.sdf"],
    cmd = "sed -e \"s|<uri>bracket.glb</uri>|<uri>$$(basename $(location :mesh))</uri>|g\" $(location bracket.sdf) > $@",
)

sdf_scene_object(
    name = "bracket_scene_object",
    src = ":bracket_selected.sdf",
    sdf_assets = [":bracket_selected_mesh"],
)

intrinsic_scene_object(
    name = "bracket",
    manifest = ":bracket_manifest.textproto",
    scene_object = ":bracket_scene_object",
)
