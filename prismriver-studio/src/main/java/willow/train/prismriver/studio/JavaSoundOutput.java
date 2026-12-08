package willow.train.prismriver.studio;

import willow.train.prismriver.api.AudioBlockRenderer;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.TrainMeetingCoupler;

import javax.sound.sampled.AudioFormat;
import javax.sound.sampled.AudioSystem;
import javax.sound.sampled.DataLine;
import javax.sound.sampled.LineUnavailableException;
import javax.sound.sampled.SourceDataLine;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Cross-platform (macOS CoreAudio & Windows WASAPI/DirectSound) real-time audio driver
 * using standard JDK javax.sound.sampled.SourceDataLine.
 * Pulls 256-sample Float32 blocks from any {@link AudioBlockRenderer} with zero allocation in the audio loop.
 */
public final class JavaSoundOutput implements AutoCloseable {

    private final AudioBlockRenderer renderer;
    private final AtomicBoolean running = new AtomicBoolean(false);
    private SourceDataLine line;
    private Thread audioThread;
    private String lastError = "";

    public JavaSoundOutput(AudioBlockRenderer renderer) {
        this.renderer = Objects.requireNonNull(renderer, "renderer");
    }

    public JavaSoundOutput(PrismriverEngine engine) {
        this((AudioBlockRenderer) engine);
    }

    public JavaSoundOutput(PrismriverEngine engine, TrainMeetingCoupler meetingCoupler) {
        this(meetingCoupler != null ? (AudioBlockRenderer) meetingCoupler : engine);
    }

    public boolean isRunning() {
        return running.get();
    }

    public String getLastError() {
        return lastError;
    }

    public synchronized void start() throws LineUnavailableException {
        if (running.get()) return;
        int sr = renderer.getConfig().sampleRate;
        int blockFrames = renderer.getConfig().blockSamples;
        AudioFormat fmt = new AudioFormat((float) sr, 16, 2, true, false);
        DataLine.Info info = new DataLine.Info(SourceDataLine.class, fmt);
        line = (SourceDataLine) AudioSystem.getLine(info);
        // ~64 ms hardware cushion (12 blocks of 256 frames * 4 bytes/frame) + pre-filled lead-in
        // prevents Windows DirectSound/WASAPI underrun crackles during heavy Swing spectrogram repaints
        int lineBufBytes = blockFrames * 4 * 12;
        line.open(fmt, lineBufBytes);
        // Producer snapshots arrive on a ~16 ms UI timer; preserve a margin while PCM is queued ahead.
        long queueNanos = Math.round((line.getBufferSize() / 4.0) * 1_000_000_000.0 / sr);
        renderer.setEventSchedulingDelayNanos(queueNanos + 50_000_000L);
        byte[] prefill = new byte[blockFrames * 4 * 4];
        line.write(prefill, 0, prefill.length);
        line.start();

        running.set(true);
        lastError = "";
        audioThread = new Thread(() -> renderLoop(blockFrames), "Prismriver-Studio-Audio");
        audioThread.setDaemon(true);
        audioThread.setPriority(Thread.MAX_PRIORITY - 1);
        audioThread.start();
    }

    private void renderLoop(int blockFrames) {
        float[] stereoFloat = new float[blockFrames * 2];
        byte[] pcmBytes = new byte[blockFrames * 4];
        while (running.get()) {
            try {
                renderer.renderBlock(stereoFloat, blockFrames);
                int p = 0;
                for (int i = 0; i < stereoFloat.length; i++) {
                    float s = FastMath.clamp(stereoFloat[i], -1.0f, 1.0f);
                    short v = (short) Math.round(s * 32767.0f);
                    pcmBytes[p++] = (byte) (v & 0xFF);
                    pcmBytes[p++] = (byte) ((v >>> 8) & 0xFF);
                }
                if (line != null && line.isOpen()) {
                    line.write(pcmBytes, 0, pcmBytes.length);
                }
            } catch (Throwable t) {
                lastError = t.getMessage();
                renderer.recordOutputUnderrun();
                try { Thread.sleep(10); } catch (InterruptedException ie) { break; }
            }
        }
    }

    @Override
    public synchronized void close() {
        running.set(false);
        if (audioThread != null) {
            audioThread.interrupt();
            try { audioThread.join(400); } catch (InterruptedException ignored) {}
            audioThread = null;
        }
        if (line != null) {
            try {
                line.stop();
                line.flush();
                line.close();
            } catch (Throwable ignored) {}
            line = null;
        }
        renderer.setEventSchedulingDelayNanos(0);
    }
}
