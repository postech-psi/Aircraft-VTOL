# Final VTOL and Jetson archive — 2026-12-10

This branch preserves the Mac Jetson working tree, local flight downloads, vehicle parameters, custom firmware sources, patches, handoff packages, ROS 2 code, model assets and existing Git history before local disk cleanup.

The `home/` snapshot contains changes that were excluded by the original top-level `.gitignore`. Embedded `.git` directories, environment credentials, upstream test signing keys and older duplicate safety/mission backups are omitted. The original `main` branch of Aircraft-VTOL remains separate.

Windows Aircraft-VTOL working changes are preserved on `archive/windows-final-2026-12-10`. The existing `devkyber/PSI-vtol-team` `year-end-flight` ref is `c21c16982facc99d245479b662432c819eeb26f5`.
