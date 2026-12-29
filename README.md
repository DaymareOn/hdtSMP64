# Faster HDT-SMP (FSMP)

Skinned-mesh physics for Skyrim **SE / AE / VR** — the actively-maintained continuation of HDT-SMP.

Maintained by DaydreamingDay / DaymareOn. Fork of [Karonar1's hdtSMP64](https://github.com/Karonar1/hdtSMP64), itself a fork of the [version](https://github.com/aers/hdtSMP64) by aers, from the [original code](https://github.com/HydrogensaysHDT/hdt-skyrimse-mods) by HydrogensaysHDT.

Mod page: <https://www.nexusmods.com/skyrimspecialedition/mods/57339>

## Documentation

Most documentation lives in the wikis; both have a sidebar linking every page.

- **Players** — the [FSMP wiki](https://github.com/DaymareOn/hdtSMP64/wiki) covers installation, configuration, the in-game config menu (via the [SKSE Menu Framework](https://www.nexusmods.com/skyrimspecialedition/mods/120352)), console commands, solving problems, and the changelog.
- **Mod authors** — the [SMP Modder Guide](https://github.com/DaymareOn/FSMP-Validator/wiki) covers authoring the physics XML and meshes, next to the XSD/Schematron schemas that define a valid file. See also `smp report` (validate a whole load order from the console) and the DynamicHDT Papyrus API (control physics from scripts), both in the FSMP wiki.
- **Developers** — building FSMP, the `smp_replay` benchmark, and the code analyses are in the wiki's "Building FSMP" section. Build steps: [How to compile your own FSMP](https://github.com/DaymareOn/hdtSMP64/wiki/6-%E2%80%90-How-to-compile-your-own-FSMP).

## Profiling

`ENABLE_TRACY=ON` --- with the vcpkg manifest feature `tracy`, which the `vs2022-windows-avx2-tracy` configure
preset sets alongside it --- links the Tracy client into the plugin and enables the `HDT_*` profiling macros in
`src/Profiling.h`. The physics hot paths carry `hdtSMP64::*` zones, one `hdtSMP64.Tick` frame mark per tick and
plots for the systems, rigid bodies and active skeletons a tick steps.
This DLL and Open Shaders each run their own Tracy client in the process, on separate ports.
Connect the profiler to each one in turn (one trace each), or capture both at once with `tracy-capture-daemon` from a
Tracy v0.15.0 release build. Use the same Tracy release as Open Shaders (v0.15.0) so one profiler opens both. The
option is off by default and normal builds are unaffected.

## Changes

For the full, maintained changelog, see the [wiki Changelog](https://github.com/DaymareOn/hdtSMP64/wiki).

## Known issues

For current known bugs, see the [Nexus bugs tab](https://nexusmods.com/skyrimspecialedition/mods/57339?tab=bugs) and [GitHub issues](https://github.com/DaymareOn/hdtSMP64/issues).

## Credits

See the [Hall of Fame](https://github.com/DaymareOn/hdtSMP64/wiki/01-%E2%80%90-Hall-of-Fame) for the full list of contributors and acknowledgements.

The plugin system API for props (`createSystem`, force fields, and the hard spring length limit) is informed by and partly adapted from [skyrim-hdt-banners](https://github.com/jpsteel/skyrim-hdt-banners) by jpsteel (GPL-3.0).
