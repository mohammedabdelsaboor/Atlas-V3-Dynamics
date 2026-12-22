# Upstream Provenance

## Source repository

The Atlas robot description used here comes from the **team-vigir**
`vigir_atlas_common` collection:

- Repository: https://github.com/team-vigir/vigir_atlas_common
- Base URDF: [`atlas_description/urdf/atlas.urdf`](https://github.com/team-vigir/vigir_atlas_common/blob/master/atlas_description/urdf/atlas.urdf)

That `atlas.urdf` was taken as the starting point and **modified** for this
project — adapted to `atlas_v3.urdf`, ported to ROS 2 Jazzy / Gazebo Harmonic,
and (for the control stack) stripped to `control/models/atlas_v3_mjc.urdf` with
`package://` prefixes removed and meshes pointed at `.stl` for MuJoCo.

## vigir_atlas_common

Common Atlas robot related files (robot model, configs, etc.).

This is pieced together from the OSRF **drcsim** project on Bitbucket
(https://bitbucket.org/osrf/drcsim/), branch `drcsim_4.2_prerelease`, commit
`c488872`.

## License

Package code in this repository is released under **Apache-2.0** (see the
individual `package.xml` files). The original Atlas model assets (meshes,
textures, URDFs) retain their upstream licenses from drcsim / vigir_atlas_common.
