package willow.train.prismriver.source;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.dsp.BiquadFilter;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.NoiseGenerator;
import willow.train.prismriver.profile.AmbientAcousticProfile;

/**
 * Parametric ambient environment soundscape synthesizer (AMBIENT bus).
 * Renders:
 * - Natural ambient wind gusts + subtle open-field stereo floor (audible even at zero train speed)
 * - VIADUCT concrete box-girder structural low-frequency resonance
 * - NOISE_BARRIER trackside mid-high reflection wash
 * - TUNNEL enclosed aerodynamic pressure roar
 * Zero heap allocation.
 */
public final class AmbientSource {

    private final NoiseGenerator noiseL;
    private final NoiseGenerator noiseR;
    private final NoiseGenerator gustNoise;
    private final BiquadFilter windLpL = new BiquadFilter();
    private final BiquadFilter windLpR = new BiquadFilter();
    private final BiquadFilter platformAir = new BiquadFilter();
    private final BiquadFilter platformSide = new BiquadFilter();
    private float platformMix;
    private final BiquadFilter windBp = new BiquadFilter();
    private final BiquadFilter viaductBp = new BiquadFilter();
    private final BiquadFilter barrierBp = new BiquadFilter();
    private final BiquadFilter tunnelLp = new BiquadFilter();

    // Aperiodic stochastic wind-gust states (zero periodic LFO regularity)
    private float gustSlow1 = 0.0f, gustSlow2 = 0.0f;
    private float gustFast1 = 0.0f, gustFast2 = 0.0f;
    private float viaductEnv = 0.0f;
    private float barrierEnv = 0.0f;
    private float tunnelEnv = 0.0f;

    public AmbientSource(long seed) {
        this.noiseL = new NoiseGenerator(seed ^ 0x4B217F93L);
        this.noiseR = new NoiseGenerator(seed ^ 0x8E531A4DL);
        this.gustNoise = new NoiseGenerator(seed ^ 0x1D7C39A5L);
    }

    public void renderStereoAdd(AmbientAcousticProfile profile, EnvironmentType envType,
                                ListenerType lisType, float ambientWindMps, float trainSpeedMps,
                                float busGain, float[] outL, float[] outR, float[] busPeaks, int busIdx,
                                int frames, float sampleRate) {
        renderStereoAdd(profile, envType, lisType, ambientWindMps, trainSpeedMps, 0.0f,
                busGain, outL, outR, busPeaks, busIdx, frames, sampleRate);
    }

    public void renderStereoAdd(AmbientAcousticProfile profile, EnvironmentType envType,
                                ListenerType lisType, float ambientWindMps, float trainSpeedMps,
                                float exteriorNearestDistMeters,
                                float busGain, float[] outL, float[] outR, float[] busPeaks, int busIdx,
                                int frames, float sampleRate) {
        renderStereoAdd(profile, envType, lisType, ambientWindMps, trainSpeedMps, exteriorNearestDistMeters,
                true, busGain, outL, outR, busPeaks, busIdx, frames, sampleRate);
    }

    public void renderStereoAdd(AmbientAcousticProfile profile, EnvironmentType envType,
                                ListenerType lisType, float ambientWindMps, float trainSpeedMps,
                                float exteriorNearestDistMeters, boolean renderSharedEnvironmentBed,
                                float busGain, float[] outL, float[] outR, float[] busPeaks, int busIdx,
                                int frames, float sampleRate) {
        if (profile == null || busGain < 1.0e-5f) return;

        float blockDur = frames / sampleRate;
        float smooth = 1.0f - (float) Math.exp(-blockDur / 0.14f);
        // The platform designation alone says nothing about a viaduct
        // or a noise barrier. Actual canopy reflections follow their sources.
        float targetViaduct = envType == EnvironmentType.VIADUCT ? 1 : 0;
        float targetBarrier = envType == EnvironmentType.NOISE_BARRIER ? 1 : 0;
        viaductEnv += (targetViaduct - viaductEnv) * smooth;
        barrierEnv += (targetBarrier - barrierEnv) * smooth;
        tunnelEnv += ((envType == EnvironmentType.TUNNEL ? 1.0f : 0.0f) - tunnelEnv) * smooth;

        boolean interior = (lisType != ListenerType.EXTERIOR);
        float trans = interior ? profile.interiorAmbientTransmission : 1.0f;

        // 1. Natural wind & open-field stereo floor (rendered once per scene when multiple trains are mixed)
        float windNorm = FastMath.clamp(ambientWindMps / 12.0f, 0.0f, 2.2f);
        float windGain = renderSharedEnvironmentBed
                ? (profile.openFieldFloorGain + profile.naturalWindGain * windNorm * windNorm * 0.45f) * trans
                : 0.0f;
        // Reflected background at an open platform has a broader spectrum
        // than wind in the open. It belongs to the scene, even between trains.
        float station = !interior && envType == EnvironmentType.STATION_PLATFORM ? 1 : 0;
        platformMix += (station - platformMix) * smooth;
        float platformGain = renderSharedEnvironmentBed ? profile.openFieldFloorGain * platformMix : 0;
        if (platformGain > 1e-6f) {
            platformAir.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 1280, 1.2f, 0);
            platformSide.configure(BiquadFilter.FilterType.BANDPASS, sampleRate, 2450, .85f, 0);
            windGain -= .75f * platformGain * trans;
        }
        float windCut = FastMath.clamp(220.0f + ambientWindMps * 42.0f, 180.0f, 1600.0f);
        windLpL.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, windCut, 0.65f, 0.0f);
        windLpR.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, windCut * 1.06f, 0.65f, 0.0f);
        windBp.configure(BiquadFilter.FilterType.BANDPASS, sampleRate,
                FastMath.clamp(380.0f + ambientWindMps * 55.0f, 320.0f, 2200.0f), 1.4f, 0.0f);

        // 2. Environment-coupled train-motion layers (Viaduct / Noise Barrier / Tunnel)
        // CRITICAL: For a stationary EXTERIOR/platform listener, train-induced structure/reflection noise
        // MUST attenuate steeply with distance so distant high-speed trains do NOT raise the station noise floor!
        float extProximity = 1.0f;
        if (!interior) {
            if (!Float.isFinite(exteriorNearestDistMeters) || exteriorNearestDistMeters > 220.0f) {
                extProximity = 0.0f;
            } else {
                float d = Math.max(0.0f, exteriorNearestDistMeters);
                float p = 10.0f / (d + 10.0f);
                extProximity = p * p; // ~0.48 at 4.5 m platform edge, ~0.03 at 50 m, ~0.002 at 200 m
            }
        }
        float speedNorm = FastMath.clamp(trainSpeedMps / 90.0f, 0.0f, 1.8f);
        float vGain = viaductEnv * profile.viaductRumbleGain * speedNorm * (interior ? 0.62f : extProximity);
        float bGain = barrierEnv * profile.noiseBarrierReflectionGain * speedNorm * (interior ? 0.42f : extProximity * 0.75f);
        float tGain = tunnelEnv * profile.tunnelEnclosedRoarGain * speedNorm * speedNorm * (interior ? 0.55f : extProximity);

        if (vGain > 1.0e-4f) {
            viaductBp.configure(BiquadFilter.FilterType.BANDPASS, sampleRate,
                    FastMath.clamp(profile.viaductResonanceHz, 35.0f, 180.0f), 2.4f, 0.0f);
        }
        if (bGain > 1.0e-4f) {
            barrierBp.configure(BiquadFilter.FilterType.BANDPASS, sampleRate,
                    FastMath.clamp(profile.noiseBarrierCenterHz, 500.0f, 3500.0f), 0.9f, 0.0f);
        }
        if (tGain > 1.0e-4f) {
            float tunnelCut = FastMath.clamp(260.0f + trainSpeedMps * 3.8f, 220.0f, 950.0f);
            tunnelLp.configure(BiquadFilter.FilterType.LOWPASS, sampleRate, tunnelCut, 0.85f, 0.0f);
        }

        float invSr = 1.0f / sampleRate;
        float aSlow = FastMath.clamp(FastMath.TWO_PI * 0.32f * invSr, 1.0e-5f, 0.05f);
        float aFast = FastMath.clamp(FastMath.TWO_PI * 1.35f * invSr, 1.0e-5f, 0.10f);
        float gSlow = (float) Math.sqrt(1.0f / aSlow) * 0.42f;
        float gFast = (float) Math.sqrt(1.0f / aFast) * 0.35f;
        float gs1 = gustSlow1, gs2 = gustSlow2;
        float gf1 = gustFast1, gf2 = gustFast2;

        float pk = busPeaks[busIdx];
        for (int i = 0; i < frames; i++) {
            gs1 += (gustNoise.nextWhite() * gSlow - gs1) * aSlow;
            gs2 += (gs1 - gs2) * aSlow;
            gf1 += (gustNoise.nextWhite() * gFast - gf1) * aFast;
            gf2 += (gf1 - gf2) * aFast;
            float gustMod = FastMath.clamp(0.84f + 0.36f * gs2 + 0.16f * gf2, 0.38f, 1.65f);

            float nL = noiseL.nextPink();
            float nR = noiseR.nextPink();
            float br = noiseL.nextBrown();

            float wL = windLpL.processSample(nL) * windGain * gustMod;
            float wR = windLpR.processSample(nR) * windGain * gustMod;
            if (platformGain > 1e-6f) {
                float mid = platformAir.processSample(nL + nR) * 1.50f;
                float side = platformSide.processSample(nL - nR) * .61f;
                wL += (mid + side) * platformGain;
                wR += (mid - side) * platformGain;
            }
            if (ambientWindMps > 2.0f) {
                float whistle = windBp.processSample(nL + nR) * windGain * 0.28f * gustMod;
                wL += whistle;
                wR += whistle * 0.85f;
            }

            float envMono = 0.0f;
            if (vGain > 1.0e-4f) {
                envMono += viaductBp.processSample(br * 2.2f + nL * 0.5f) * vGain;
            }
            if (bGain > 1.0e-4f) {
                envMono += barrierBp.processSample(nL + nR) * bGain;
            }
            if (tGain > 1.0e-4f) {
                envMono += tunnelLp.processSample(br * 1.9f + nR * 0.7f) * tGain;
            }

            float sL = (wL + envMono) * busGain;
            float sR = (wR + envMono) * busGain;
            outL[i] += sL;
            outR[i] += sR;
            float a = Math.max(Math.abs(sL), Math.abs(sR));
            if (a > pk) pk = a;
        }
        busPeaks[busIdx] = pk;
        gustSlow1 = FastMath.flushDenormal(gs1);
        gustSlow2 = FastMath.flushDenormal(gs2);
        gustFast1 = FastMath.flushDenormal(gf1);
        gustFast2 = FastMath.flushDenormal(gf2);
        windLpL.flushState();
        windLpR.flushState();
        windBp.flushState();
        viaductBp.flushState();
        barrierBp.flushState();
        tunnelLp.flushState();
    }
}
