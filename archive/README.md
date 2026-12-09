# VTOL project archive, 10 December 2026

This branch includes the final Windows working tree and changes from the Ubuntu aircraft workspaces. The Mac Jetson working tree and flight downloads are on `archive/mac-jetson-final-2026-12-10`. The related team's flight branch is `devkyber/PSI-vtol-team` at `c21c16982facc99d245479b662432c819eeb26f5`.

The release contains separate Windows, Ubuntu and Mac snapshots. These include Windows simulation outputs, the Ubuntu trial directories, the Mac Aircraft-VTOL simulation outputs, and code and configuration files. The Mac file index also records symbolic links from the Mac Jetson archive. Windows and Ubuntu SITL trials are simulator data. Download an origin's index and every ZIP with that origin's prefix into a single directory. Each distinct file is stored once per origin. Repeated paths reference the same SHA-256 object in the index.

Run `python restore_snapshot.py windows-index.json restored-windows` with Python 3.9 or later. Use the corresponding index name for Mac or Ubuntu. The destination must be new. The script checks the size and SHA-256 of every restored file. Symbolic links are recorded in the index for review since their targets depend on the original installation.

For Ubuntu vendor checkouts, the index lists upstream repository URLs and commits. Local source changes, binary Git diffs and untracked source files are in the snapshot. Generated ROS build and installation directories, Python caches, virtual environments and embedded Git internals were omitted. Aircraft-specific upstream changes are also browsable under `archive/ubuntu`. Model binaries and test outputs can be found in the release assets.
