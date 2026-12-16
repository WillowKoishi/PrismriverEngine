# PrismriverEngine · Core 0.2 / Studio 0.3

Universal, parametric, composable, zero-allocation procedural train audio engine built in pure **Java 17** for **NeoForge 1.20.x / 1.21.x** (OpenAL) with a cross-platform **macOS & Windows** Desktop Audio Studio GUI.

## Modules

| Module | Artifact | Description |
|---|---|---|
| `prismriver-core` | `prismriver-core/build/libs/prismriver-core-0.2.0-SNAPSHOT.jar` | Zero-dependency Java 17 DSP & acoustic engine JAR (safe for Minecraft Jar-in-Jar) |
| `prismriver-openal` | `prismriver-openal/build/libs/prismriver-openal-0.2.0-SNAPSHOT.jar` | NeoForge 1.20/1.21 LWJGL3 OpenAL streaming adapter (no LWJGL repackaging) |
| `prismriver-studio` | `prismriver-studio/build/libs/prismriver-studio-0.3.0-SNAPSHOT.jar` | Self-contained macOS & Windows Swing workbench for live auditioning, spectrum/spectrogram analysis, JSON tuning, and WAV export |
| `prismriver-bench` | Verification & Benchmark runner | Acceptance tests (16/128-car O(1), 486.1 km/h Doppler, OpenAL mock, P95/P99 latency benchmarks, offline WAV samples) |

## Quick Start

Studio defaults to the eight-car CRH380A. Select CRH380AL for the sixteen-car formation. The [CRH380A listening guide](docs/CRH380A.md) covers vehicle geometry, propagation, the reference flybys, and the limits of the estimated parameters.

### 1. Build All JARs & Run Verification Suite
```bash
./gradlew build :prismriver-bench:run
```

On Windows use `gradlew.bat build :prismriver-bench:run`. Compare the two `350kmh_25m` WAV files in `prismriver-bench/build/wav-samples/`.

Run `./gradlew :prismriver-studio:audition` to render eleven stereo previews in `prismriver-studio/build/auditions/`, including a full-length 16-car departure, a 400 m service stop, a slow station arrival, a close-up brake preview, a 16-car pass at 270 km/h and a short tunnel as heard from the rear of a sixteen-car train. They use the same controls as the live Studio, with no recordings or per-file normalization. The normal build also exercises all 23 scenarios and six meeting presets without opening an audio device.

### 2. Launch Desktop Studio GUI (macOS & Windows)
Requires Java 17+ (`java -version`).
```bash
java -jar prismriver-studio/build/libs/prismriver-studio-0.3.0-SNAPSHOT.jar
```
- **Windows:** Double-click `run-prismriver-studio.bat`
- **macOS:** Double-click `run-prismriver-studio.command` (first run: `chmod +x run-prismriver-studio.command`)

## Documentation
- [Studio 中文使用指南](docs/STUDIO_GUIDE.md)
- [CRH380A 与 CRH380AL 试听及建模说明](docs/CRH380A.md)
- [轮轨冲击与制动声接入](docs/WHEEL_RAIL_BRAKE_AUDIO.md)
- [MC 模组完整接入指南](docs/MC_MOD_INTEGRATION_GUIDE.md)
- [Spec v0.2](docs/PrismriverEngine_Spec_v0.2.md)
- [NeoForge 1.20 / 1.21 Integration Guide](docs/NEOFORGE_INTEGRATION.md)
- Load `crh380a` or `crh380al` with `ProfileLoader.loadBuiltin`, then call `VehicleAcousticGraph.buildFormation(preset)`. Both share the acoustic parameters in `prismriver-core/src/main/resources/presets/crh380al_6041l.json`. The original `crh380al_6041l` loader ID remains available.
