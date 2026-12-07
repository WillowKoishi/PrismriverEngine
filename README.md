# PrismriverEngine (v0.2)

Universal, parametric, composable, zero-allocation procedural train audio engine built in pure **Java 17** for **NeoForge 1.20.x / 1.21.x** (OpenAL) with a cross-platform **macOS & Windows** Desktop Audio Studio GUI.

## Modules

| Module | Artifact | Description |
|---|---|---|
| `prismriver-core` | `prismriver-core/build/libs/prismriver-core-0.2.0-SNAPSHOT.jar` | Zero-dependency Java 17 DSP & acoustic engine JAR (safe for Minecraft Jar-in-Jar) |
| `prismriver-openal` | `prismriver-openal/build/libs/prismriver-openal-0.2.0-SNAPSHOT.jar` | NeoForge 1.20/1.21 LWJGL3 OpenAL streaming adapter (no LWJGL repackaging) |
| `prismriver-studio` | `prismriver-studio/build/libs/prismriver-studio-0.2.0-SNAPSHOT.jar` | Self-contained macOS & Windows Swing workbench for live auditioning, spectrum/spectrogram analysis, JSON tuning, and WAV export |
| `prismriver-bench` | Verification & Benchmark runner | Acceptance tests (16/128-car O(1), 486.1 km/h Doppler, OpenAL mock, P95/P99 latency benchmarks, offline WAV samples) |

## Quick Start

### 1. Build All JARs & Run Verification Suite
```bash
gradle build :prismriver-bench:run
```

### 2. Launch Desktop Studio GUI (macOS & Windows)
Requires Java 17+ (`java -version`).
```bash
java -jar prismriver-studio/build/libs/prismriver-studio-0.2.0-SNAPSHOT.jar
```
- **Windows:** Double-click `run-prismriver-studio.bat`
- **macOS:** Double-click `run-prismriver-studio.command` (first run: `chmod +x run-prismriver-studio.command`)

## Documentation
- [Spec v0.2](docs/PrismriverEngine_Spec_v0.2.md)
- [NeoForge 1.20 / 1.21 Integration Guide](docs/NEOFORGE_INTEGRATION.md)
- Built-in Reference Preset: `prismriver-core/src/main/resources/presets/crh380al_6041l.json`
