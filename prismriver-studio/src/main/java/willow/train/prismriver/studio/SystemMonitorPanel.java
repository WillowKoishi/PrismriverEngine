package willow.train.prismriver.studio;

import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.RenderStats;
import willow.train.prismriver.runtime.TrainMeetingCoupler;

import javax.swing.JPanel;
import javax.swing.SwingWorker;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.management.MemoryMXBean;
import java.lang.management.MemoryUsage;
import java.lang.management.OperatingSystemMXBean;
import java.lang.management.ThreadMXBean;
import java.util.List;

/**
 * 窗口左下角常驻系统资源与音频实时负荷可视化面板。
 * 实时展示：进程/系统 CPU 占用、JVM 堆内存、物理内存(RAM)、DSP 音频块负载率、
 * 实时历史趋势折线图（Sparkline）、活跃线程数、GC 统计与音频欠载计数。
 */
public final class SystemMonitorPanel extends JPanel {

    private static final int HISTORY_LEN = 64;

    private static final Color BG_PANEL = new Color(24, 29, 38);
    private static final Color BG_PLOT = new Color(16, 20, 27);
    private static final Color BORDER_COL = new Color(48, 58, 74);
    private static final Color FG_TITLE = new Color(64, 200, 255);
    private static final Color FG_TEXT = new Color(218, 228, 240);
    private static final Color FG_MUTED = new Color(145, 160, 180);

    private static final Color COL_CPU = new Color(64, 205, 255);
    private static final Color COL_SYS_CPU = new Color(140, 155, 255);
    private static final Color COL_HEAP = new Color(85, 220, 145);
    private static final Color COL_RAM = new Color(175, 130, 255);
    private static final Color COL_DSP = new Color(245, 185, 65);
    private static final Color COL_WARN = new Color(245, 95, 85);

    private final PrismriverEngine engine;
    private final TrainMeetingCoupler meetingCoupler;
    private final OperatingSystemMXBean osBean = ManagementFactory.getOperatingSystemMXBean();
    private final MemoryMXBean memBean = ManagementFactory.getMemoryMXBean();
    private final ThreadMXBean threadBean = ManagementFactory.getThreadMXBean();
    private final List<GarbageCollectorMXBean> gcBeans = ManagementFactory.getGarbageCollectorMXBeans();
    private final int cpuCores = Math.max(1, Runtime.getRuntime().availableProcessors());

    // Rolling history rings (0..100%)
    private final float[] procCpuHist = new float[HISTORY_LEN];
    private final float[] sysCpuHist = new float[HISTORY_LEN];
    private final float[] heapPctHist = new float[HISTORY_LEN];
    private final float[] dspLoadHist = new float[HISTORY_LEN];
    private int histCursor = 0;

    // Latest sampled metrics
    private float procCpuPct = 0.0f;
    private float sysCpuPct = 0.0f;
    private float heapUsedMb = 0.0f;
    private float heapCommittedMb = 0.0f;
    private float heapMaxMb = 1.0f;
    private float heapPct = 0.0f;
    private float nonHeapMb = 0.0f;
    private float sysRamUsedGb = 0.0f;
    private float sysRamTotalGb = 0.0f;
    private float sysRamPct = 0.0f;
    private float dspLoadPct = 0.0f;
    private float dspAvgMs = 0.0f;
    private float dspP95Ms = 0.0f;
    private int threadCount = 0;
    private long gcCount = 0;
    private long gcTimeMs = 0;
    private long underruns = 0;
    private long lastSampleNanos, lastCpuNanos, lastCpuWallNanos;
    private boolean osReadPending;

    private record SystemLoad(long wallNanos, long cpuNanos, double systemLoad, long total, long free) {}

    public SystemMonitorPanel(PrismriverEngine engine) {
        this(engine, null);
    }

    public SystemMonitorPanel(PrismriverEngine engine, TrainMeetingCoupler meetingCoupler) {
        this.engine = engine;
        this.meetingCoupler = meetingCoupler;
        setPreferredSize(new Dimension(360, 178));
        setMinimumSize(new Dimension(320, 172));
        setBackground(BG_PANEL);
        setOpaque(true);
        tickUpdate();
    }

    /** The EDT updates the meters at 4 Hz without waiting for the OS counters. */
    public void tickUpdate() {
        long now = System.nanoTime();
        if (now - lastSampleNanos >= 250_000_000L) {
            lastSampleNanos = now;
            sampleNow();
            repaint();
        }
    }

    // On Windows the process load counter can stall for hundreds of ms.
    // Keep one outstanding read and compute process utilization from CPU time.
    private void requestSystemLoad() {
        if (osReadPending || !(osBean instanceof com.sun.management.OperatingSystemMXBean os)) return;
        osReadPending = true;
        new SwingWorker<SystemLoad, Void>() {
            @Override protected SystemLoad doInBackground() {
                return new SystemLoad(System.nanoTime(), os.getProcessCpuTime(), os.getCpuLoad(),
                        os.getTotalMemorySize(), os.getFreeMemorySize());
            }

            @Override protected void done() {
                osReadPending = false;
                try {
                    applySystemLoad(get());
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                } catch (java.util.concurrent.ExecutionException unavailable) {
                    // Keep the last successful values when the platform has no counters.
                }
            }
        }.execute();
    }

    private void applySystemLoad(SystemLoad sample) {
        long wall = sample.wallNanos - lastCpuWallNanos;
        if (lastCpuWallNanos != 0 && wall > 0 && sample.cpuNanos >= lastCpuNanos && lastCpuNanos >= 0) {
            procCpuPct = FastMath.clamp(100f * (sample.cpuNanos - lastCpuNanos) / wall / cpuCores, 0, 100);
        }
        lastCpuWallNanos = sample.wallNanos;
        lastCpuNanos = sample.cpuNanos;
        if (sample.systemLoad >= 0) sysCpuPct = FastMath.clamp((float) sample.systemLoad * 100, 0, 100);
        if (sample.total > 0 && sample.free >= 0) {
            sysRamTotalGb = sample.total / (1024.0f * 1024 * 1024);
            sysRamUsedGb = Math.max(0L, sample.total - sample.free) / (1024.0f * 1024 * 1024);
            sysRamPct = FastMath.clamp(100 * sysRamUsedGb / sysRamTotalGb, 0, 100);
        }
    }

    private void sampleNow() {
        requestSystemLoad();

        // 2. JVM Heap & Non-Heap Memory
        MemoryUsage heap = memBean.getHeapMemoryUsage();
        MemoryUsage nonHeap = memBean.getNonHeapMemoryUsage();
        heapUsedMb = heap.getUsed() / (1024.0f * 1024.0f);
        heapCommittedMb = heap.getCommitted() / (1024.0f * 1024.0f);
        long maxBytes = heap.getMax() > 0 ? heap.getMax() : Math.max(1L, heap.getCommitted());
        heapMaxMb = maxBytes / (1024.0f * 1024.0f);
        heapPct = FastMath.clamp((heapUsedMb / Math.max(1.0f, heapMaxMb)) * 100.0f, 0.0f, 100.0f);
        nonHeapMb = Math.max(0L, nonHeap.getUsed()) / (1024.0f * 1024.0f);

        // 3. Threads & GC
        threadCount = threadBean.getThreadCount();
        long cSum = 0;
        long tSum = 0;
        for (int i = 0; i < gcBeans.size(); i++) {
            GarbageCollectorMXBean gc = gcBeans.get(i);
            long c = gc.getCollectionCount();
            long t = gc.getCollectionTime();
            if (c > 0) cSum += c;
            if (t > 0) tSum += t;
        }
        gcCount = cSum;
        gcTimeMs = tSum;

        // 4. Real-Time DSP Budget Load (reports combined two-train load when TrainMeetingCoupler is active)
        RenderStats.TimingSummary ts = engine.getStats().computeTimingSummary();
        float deadlineMs = engine.getConfig().blockDurationSeconds() * 1000.0f;
        if (meetingCoupler != null && meetingCoupler.enabled) {
            RenderStats.TimingSummary oncTs = meetingCoupler.getOncomingEngine().getStats().computeTimingSummary();
            float combinedInstant = meetingCoupler.vizCombinedDspMs;
            dspAvgMs = Math.max(combinedInstant, ts.avgMs + oncTs.avgMs);
            dspP95Ms = Math.max(combinedInstant, ts.p95Ms + oncTs.p95Ms);
            underruns = ts.underruns + oncTs.underruns;
        } else {
            dspAvgMs = ts.avgMs;
            dspP95Ms = ts.p95Ms;
            underruns = ts.underruns;
        }
        dspLoadPct = FastMath.clamp((dspP95Ms / Math.max(0.1f, deadlineMs)) * 100.0f, 0.0f, 100.0f);

        // Push into history ring
        procCpuHist[histCursor] = procCpuPct;
        sysCpuHist[histCursor] = sysCpuPct;
        heapPctHist[histCursor] = heapPct;
        dspLoadHist[histCursor] = dspLoadPct;
        histCursor = (histCursor + 1) % HISTORY_LEN;
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);

        int w = getWidth();
        int h = getHeight();
        int pad = 8;

        // Outer card border
        g2.setColor(BG_PANEL);
        g2.fillRect(0, 0, w, h);
        g2.setColor(BORDER_COL);
        g2.drawRect(0, 0, w - 1, h - 1);

        // Header line
        g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 12));
        g2.setColor(FG_TITLE);
        g2.drawString("系统资源与实时音频负荷", pad, 17);

        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        g2.setColor(FG_MUTED);
        String rightHdr = String.format("%d核 | %d线程", cpuCores, threadCount);
        int rw = g2.getFontMetrics().stringWidth(rightHdr);
        g2.drawString(rightHdr, w - pad - rw, 16);

        // 4 compact metric bars
        int y = 26;
        int rowStep = 20;
        drawMetricBar(g2, pad, y, w - pad * 2, "进程/系统CPU",
                String.format("%.1f%% / %.0f%%", procCpuPct, sysCpuPct),
                procCpuPct, sysCpuPct, COL_CPU, COL_SYS_CPU);
        y += rowStep;
        drawMetricBar(g2, pad, y, w - pad * 2, "JVM 堆内存",
                String.format("%.0f / %.0f MB", heapUsedMb, heapCommittedMb),
                heapPct, -1.0f, COL_HEAP, null);
        y += rowStep;
        drawMetricBar(g2, pad, y, w - pad * 2, "系统物理RAM",
                sysRamTotalGb > 0 ? String.format("%.1f / %.1f GB (%.0f%%)", sysRamUsedGb, sysRamTotalGb, sysRamPct) : "N/A",
                sysRamPct, -1.0f, COL_RAM, null);
        y += rowStep;
        Color dspCol = dspLoadPct > 65.0f ? COL_WARN : COL_DSP;
        drawMetricBar(g2, pad, y, w - pad * 2, "DSP实时负荷",
                String.format("P95 %.2fms (%.1f%%)", dspP95Ms, dspLoadPct),
                dspLoadPct, -1.0f, dspCol, null);

        // Mini real-time sparkline plot
        int plotY = y + rowStep + 2;
        int plotH = Math.max(32, h - plotY - 22);
        int plotW = w - pad * 2;
        g2.setColor(BG_PLOT);
        g2.fillRect(pad, plotY, plotW, plotH);
        g2.setColor(new Color(34, 42, 55));
        g2.drawLine(pad, plotY + plotH / 2, pad + plotW, plotY + plotH / 2);
        g2.drawRect(pad, plotY, plotW, plotH);

        drawSparkline(g2, sysCpuHist, pad, plotY, plotW, plotH, new Color(140, 155, 255, 140), false);
        drawSparkline(g2, heapPctHist, pad, plotY, plotW, plotH, new Color(85, 220, 145, 185), false);
        drawSparkline(g2, procCpuHist, pad, plotY, plotW, plotH, COL_CPU, true);
        drawSparkline(g2, dspLoadHist, pad, plotY, plotW, plotH, COL_DSP, false);

        // Plot legend inside top-left
        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        int lx = pad + 5;
        int ly = plotY + 11;
        lx = drawLegendDot(g2, lx, ly, COL_CPU, "进程CPU");
        lx = drawLegendDot(g2, lx + 6, ly, COL_SYS_CPU, "总CPU");
        lx = drawLegendDot(g2, lx + 6, ly, COL_HEAP, "堆内存");
        drawLegendDot(g2, lx + 6, ly, COL_DSP, "DSP");

        // Footer micro-telemetry strip (GC / Non-heap / Underruns)
        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        g2.setColor(underruns > 0 ? COL_WARN : FG_MUTED);
        String foot = String.format("非堆:%.0fMB | GC:%d次(%dms) | DSP均值:%.2fms | 欠载:%d",
                nonHeapMb, gcCount, gcTimeMs, dspAvgMs, underruns);
        g2.drawString(foot, pad, h - 6);
    }

    private int drawLegendDot(Graphics2D g2, int x, int y, Color col, String label) {
        g2.setColor(col);
        g2.fillRect(x, y - 7, 6, 6);
        g2.setColor(new Color(185, 200, 218));
        g2.drawString(label, x + 9, y);
        return x + 9 + g2.getFontMetrics().stringWidth(label);
    }

    private void drawMetricBar(Graphics2D g2, int x, int y, int width, String label, String valueText,
                               float primaryPct, float secondaryPct, Color primaryCol, Color secondaryCol) {
        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 11));
        g2.setColor(FG_TEXT);
        g2.drawString(label, x, y + 9);

        g2.setColor(FG_MUTED);
        int vw = g2.getFontMetrics().stringWidth(valueText);
        g2.drawString(valueText, x + width - vw, y + 9);

        int barY = y + 12;
        int barH = 5;
        g2.setColor(BG_PLOT);
        g2.fillRoundRect(x, barY, width, barH, 3, 3);

        if (secondaryPct >= 0.0f && secondaryCol != null) {
            int sw = Math.round(width * FastMath.clamp(secondaryPct / 100.0f, 0.0f, 1.0f));
            g2.setColor(new Color(secondaryCol.getRed(), secondaryCol.getGreen(), secondaryCol.getBlue(), 110));
            g2.fillRoundRect(x, barY, Math.max(0, sw), barH, 3, 3);
        }
        int pw = Math.round(width * FastMath.clamp(primaryPct / 100.0f, 0.0f, 1.0f));
        g2.setColor(primaryCol);
        g2.fillRoundRect(x, barY, Math.max(0, pw), barH, 3, 3);
    }

    private void drawSparkline(Graphics2D g2, float[] ring, int x, int y, int w, int h, Color col, boolean fillArea) {
        g2.setStroke(new BasicStroke(1.3f));
        int prevX = x;
        int prevY = y + h - 1;
        for (int i = 0; i < HISTORY_LEN; i++) {
            int idx = (histCursor + i) % HISTORY_LEN;
            float v = FastMath.clamp(ring[idx] / 100.0f, 0.0f, 1.0f);
            int px = x + Math.round((i / (float) (HISTORY_LEN - 1)) * w);
            int py = y + h - 2 - Math.round(v * (h - 4));
            if (fillArea && i > 0) {
                g2.setColor(new Color(col.getRed(), col.getGreen(), col.getBlue(), 34));
                g2.drawLine(px, py, px, y + h - 1);
            }
            if (i > 0) {
                g2.setColor(col);
                g2.drawLine(prevX, prevY, px, py);
            }
            prevX = px;
            prevY = py;
        }
        g2.setStroke(new BasicStroke(1.0f));
    }
}
