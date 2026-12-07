package willow.train.prismriver.studio;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.dsp.FftAnalyzer;
import willow.train.prismriver.runtime.PrismriverEngine;

import javax.swing.JPanel;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;

/**
 * Dual-view real-time FFT Spectrum + scrolling Waterfall Spectrogram (0 - 6 kHz focus)
 * for inspecting PWM carrier sidebands (400 Hz / 1000 Hz), synchronous rays, gearbox mesh, and Doppler sweeps.
 */
public final class SpectrumPanel extends JPanel {

    private static final int FFT_SIZE = 2048;
    private static final float MAX_DISPLAY_HZ = 6000.0f;

    private final PrismriverEngine engine;
    private final FftAnalyzer fft = new FftAnalyzer(FFT_SIZE);
    private final float[] monoScratch = new float[FFT_SIZE];
    private final float[] magDb = new float[FFT_SIZE / 2 + 1];
    private final float[] smoothDb = new float[FFT_SIZE / 2 + 1];

    private BufferedImage spectrogram;
    private int specWriteX = 0;

    public SpectrumPanel(PrismriverEngine engine) {
        this.engine = engine;
        setPreferredSize(new Dimension(640, 290));
        setBackground(new Color(14, 17, 23));
        for (int i = 0; i < smoothDb.length; i++) smoothDb[i] = -96.0f;
    }

    public void tickAnalysis() {
        engine.copyRecentMonoSamples(monoScratch, FFT_SIZE);
        fft.computeMagnitudeDb(monoScratch, magDb);
        for (int i = 0; i < magDb.length; i++) {
            smoothDb[i] = smoothDb[i] * 0.55f + magDb[i] * 0.45f;
        }
        updateSpectrogramColumn();
        repaint();
    }

    private void updateSpectrogramColumn() {
        int w = Math.max(200, getWidth() - 56);
        int h = Math.max(80, (getHeight() - 36) / 2);
        if (spectrogram == null || spectrogram.getWidth() != w || spectrogram.getHeight() != h) {
            spectrogram = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
            specWriteX = 0;
        }
        float sr = engine.getConfig().sampleRate;
        int maxBin = Math.min(magDb.length - 1, (int) (MAX_DISPLAY_HZ / (sr / FFT_SIZE)));
        int x = specWriteX % w;
        for (int py = 0; py < h; py++) {
            float normY = 1.0f - (py / (float) Math.max(1, h - 1));
            int bin = Math.min(maxBin, (int) (normY * maxBin));
            float db = smoothDb[bin];
            spectrogram.setRGB(x, py, dbToHeatmapRgb(db));
        }
        specWriteX = (specWriteX + 1) % w;
    }

    private static int dbToHeatmapRgb(float db) {
        float t = FastMath.clamp((db + 88.0f) / 76.0f, 0.0f, 1.0f);
        int r, g, b;
        if (t < 0.25f) {
            float k = t / 0.25f;
            r = (int) (10 + 18 * k);
            g = (int) (14 + 34 * k);
            b = (int) (26 + 96 * k);
        } else if (t < 0.55f) {
            float k = (t - 0.25f) / 0.30f;
            r = (int) (28 + 30 * k);
            g = (int) (48 + 145 * k);
            b = (int) (122 + 98 * k);
        } else if (t < 0.80f) {
            float k = (t - 0.55f) / 0.25f;
            r = (int) (58 + 190 * k);
            g = (int) (193 + 42 * k);
            b = (int) (220 - 165 * k);
        } else {
            float k = (t - 0.80f) / 0.20f;
            r = (int) (248 + 7 * k);
            g = (int) (235 - 120 * k);
            b = (int) (55 + 20 * k);
        }
        return (r << 16) | (g << 8) | b;
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        int w = getWidth();
        int h = getHeight();
        int padL = 44;
        int padR = 12;
        int plotW = Math.max(60, w - padL - padR);
        int topH = Math.max(60, (h - 36) / 2);
        int botY = topH + 24;
        int botH = Math.max(60, h - botY - 12);

        float sr = engine.getConfig().sampleRate;
        int maxBin = Math.min(smoothDb.length - 1, (int) (MAX_DISPLAY_HZ / (sr / FFT_SIZE)));

        // Top: Instantaneous FFT Spectrum
        g2.setColor(new Color(20, 25, 34));
        g2.fillRect(padL, 10, plotW, topH);
        g2.setColor(new Color(42, 50, 64));
        g2.drawRect(padL, 10, plotW, topH);

        g2.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 10));
        // Frequency grid lines (every 1000 Hz)
        for (int f = 0; f <= 6000; f += 1000) {
            int gx = padL + (int) ((f / MAX_DISPLAY_HZ) * plotW);
            g2.setColor(new Color(34, 42, 55));
            g2.drawLine(gx, 10, gx, 10 + topH);
            g2.setColor(new Color(145, 160, 180));
            g2.drawString(f == 0 ? "0" : (f / 1000 + "k"), gx - 6, 10 + topH + 12);
        }
        // Highlight 400 Hz and 1000 Hz reference markers
        drawMarkerHz(g2, 400.0f, "400", padL, 10, plotW, topH, new Color(80, 210, 255, 90));
        drawMarkerHz(g2, 1000.0f, "1k", padL, 10, plotW, topH, new Color(110, 255, 175, 90));

        // dB grid lines
        for (int db = -80; db <= 0; db += 20) {
            float norm = (db + 90.0f) / 90.0f;
            int gy = 10 + topH - (int) (norm * topH);
            g2.setColor(new Color(32, 39, 50));
            g2.drawLine(padL, gy, padL + plotW, gy);
            g2.setColor(new Color(130, 145, 165));
            g2.drawString(db + "dB", 4, gy + 3);
        }

        // Spectrum trace
        g2.setColor(new Color(64, 214, 255));
        int prevX = padL;
        int prevY = 10 + topH;
        float peakHz = 0.0f;
        float peakDb = -100.0f;
        for (int b = 1; b <= maxBin; b++) {
            float db = smoothDb[b];
            if (db > peakDb) {
                peakDb = db;
                peakHz = b * (sr / FFT_SIZE);
            }
            int px = padL + (int) ((b / (float) maxBin) * plotW);
            float norm = FastMath.clamp((db + 90.0f) / 90.0f, 0.0f, 1.0f);
            int py = 10 + topH - (int) (norm * topH);
            if (b > 1) {
                g2.drawLine(prevX, prevY, px, py);
            }
            prevX = px;
            prevY = py;
        }

        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 11));
        g2.setColor(new Color(200, 220, 240));
        g2.drawString(String.format("FFT 实时频谱 (0-6 kHz) | 峰值: %.0f Hz (%.1f dB)", peakHz, peakDb),
                padL + 8, 23);

        // Bottom: Scrolling Waterfall Spectrogram (time left->right, freq bottom->top)
        g2.setColor(new Color(20, 25, 34));
        g2.fillRect(padL, botY, plotW, botH);
        if (spectrogram != null) {
            int sw = spectrogram.getWidth();
            int sh = spectrogram.getHeight();
            int split = specWriteX % sw;
            int rightPart = sw - split;
            // Draw older half on left, newest column on right edge
            g2.drawImage(spectrogram, padL, botY, padL + rightPart, botY + botH,
                    split, 0, sw, sh, null);
            if (split > 0) {
                g2.drawImage(spectrogram, padL + rightPart, botY, padL + sw, botY + botH,
                        0, 0, split, sh, null);
            }
        }
        g2.setColor(new Color(42, 50, 64));
        g2.drawRect(padL, botY, plotW, botH);
        g2.setColor(new Color(230, 238, 248));
        g2.drawString("瀑布语谱图 (时间 →，频率 0-6 kHz ↑)", padL + 8, botY + 14);
        g2.setFont(new Font(Font.MONOSPACED, Font.PLAIN, 10));
        g2.setColor(new Color(130, 145, 165));
        g2.drawString("6kHz", 6, botY + 12);
        g2.drawString("3kHz", 6, botY + botH / 2 + 4);
        g2.drawString("0Hz", 10, botY + botH - 2);
    }

    private void drawMarkerHz(Graphics2D g2, float hz, String label, int padL, int topY, int plotW, int topH, Color c) {
        int mx = padL + (int) ((hz / MAX_DISPLAY_HZ) * plotW);
        g2.setColor(c);
        g2.drawLine(mx, topY, mx, topY + topH);
    }
}
