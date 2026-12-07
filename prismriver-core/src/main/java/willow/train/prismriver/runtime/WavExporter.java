package willow.train.prismriver.runtime;

import willow.train.prismriver.dsp.FastMath;

import java.io.BufferedOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Offline WAV exporter writing standard 48 kHz Stereo Float32 (IEEE_FLOAT) or 16-bit PCM WAV files
 * for deterministic A/B verification, spectral analysis, and Studio export.
 */
public final class WavExporter {

    private WavExporter() {}

    public static void writePcm16Stereo(Path outputPath, int sampleRate, float[] interleavedStereo, int totalFrames)
            throws IOException {
        int channels = 2;
        int bytesPerSample = 2;
        int dataBytes = totalFrames * channels * bytesPerSample;
        int riffChunkSize = 36 + dataBytes;

        ByteBuffer hdr = ByteBuffer.allocate(44).order(ByteOrder.LITTLE_ENDIAN);
        hdr.put(new byte[]{'R', 'I', 'F', 'F'});
        hdr.putInt(riffChunkSize);
        hdr.put(new byte[]{'W', 'A', 'V', 'E'});
        hdr.put(new byte[]{'f', 'm', 't', ' '});
        hdr.putInt(16); // PCM fmt chunk size
        hdr.putShort((short) 1); // PCM
        hdr.putShort((short) channels);
        hdr.putInt(sampleRate);
        hdr.putInt(sampleRate * channels * bytesPerSample);
        hdr.putShort((short) (channels * bytesPerSample));
        hdr.putShort((short) 16);
        hdr.put(new byte[]{'d', 'a', 't', 'a'});
        hdr.putInt(dataBytes);

        if (outputPath.getParent() != null) {
            Files.createDirectories(outputPath.getParent());
        }
        try (OutputStream os = new BufferedOutputStream(Files.newOutputStream(outputPath))) {
            os.write(hdr.array());
            byte[] buf = new byte[4096];
            int pos = 0;
            int totalSamples = totalFrames * channels;
            for (int i = 0; i < totalSamples; i++) {
                float s = FastMath.clamp(interleavedStereo[i], -1.0f, 1.0f);
                short v = (short) Math.round(s * 32767.0f);
                buf[pos++] = (byte) (v & 0xFF);
                buf[pos++] = (byte) ((v >>> 8) & 0xFF);
                if (pos >= buf.length) {
                    os.write(buf, 0, pos);
                    pos = 0;
                }
            }
            if (pos > 0) os.write(buf, 0, pos);
        }
    }

    public static void writeFloat32Stereo(Path outputPath, int sampleRate, float[] interleavedStereo, int totalFrames)
            throws IOException {
        int channels = 2;
        int bytesPerSample = 4;
        int dataBytes = totalFrames * channels * bytesPerSample;
        int riffChunkSize = 36 + dataBytes;

        ByteBuffer hdr = ByteBuffer.allocate(44).order(ByteOrder.LITTLE_ENDIAN);
        hdr.put(new byte[]{'R', 'I', 'F', 'F'});
        hdr.putInt(riffChunkSize);
        hdr.put(new byte[]{'W', 'A', 'V', 'E'});
        hdr.put(new byte[]{'f', 'm', 't', ' '});
        hdr.putInt(16);
        hdr.putShort((short) 3); // IEEE Float
        hdr.putShort((short) channels);
        hdr.putInt(sampleRate);
        hdr.putInt(sampleRate * channels * bytesPerSample);
        hdr.putShort((short) (channels * bytesPerSample));
        hdr.putShort((short) 32);
        hdr.put(new byte[]{'d', 'a', 't', 'a'});
        hdr.putInt(dataBytes);

        if (outputPath.getParent() != null) {
            Files.createDirectories(outputPath.getParent());
        }
        try (OutputStream os = new BufferedOutputStream(Files.newOutputStream(outputPath))) {
            os.write(hdr.array());
            ByteBuffer bb = ByteBuffer.allocate(4096).order(ByteOrder.LITTLE_ENDIAN);
            int totalSamples = totalFrames * channels;
            for (int i = 0; i < totalSamples; i++) {
                bb.putFloat(interleavedStereo[i]);
                if (!bb.hasRemaining()) {
                    os.write(bb.array());
                    bb.clear();
                }
            }
            if (bb.position() > 0) {
                os.write(bb.array(), 0, bb.position());
            }
        }
    }
}
