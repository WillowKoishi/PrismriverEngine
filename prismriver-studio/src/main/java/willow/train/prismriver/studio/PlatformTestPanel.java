package willow.train.prismriver.studio;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.profile.BrakeAcousticProfile;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.profile.ExteriorLineSourceConfig;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.propagation.FiniteLineSource;
import willow.train.prismriver.runtime.PrismriverEngine;

import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.JSlider;
import java.awt.BasicStroke;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.GridLayout;
import java.awt.Insets;
import java.awt.RenderingHints;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Rectangle2D;
import java.awt.geom.RoundRectangle2D;

/**
 * 独立「站台测试专场」交互面板（车外静止听音专用）。
 * 提供：
 * 1. 高铁站台 2D 俯视动态场景（站台雨棚、黄色安全线、可拖动静止乘客位置、16节编组通过与多普勒声线）
 * 2. 显示运行状态及五组总线的相对峰值
 * 3. 一键站台测试工况（出站加速、进站制动、45/180/270/350/486.1 km/h 通过、一键重放通过）
 * 4. 车外专用声学算法实时参数滑块与站台距离滑块
 */
public final class PlatformTestPanel extends JPanel {

    private static final Color BG_PANEL = new Color(24, 29, 38);
    private static final Color BG_CARD = new Color(34, 41, 53);
    private static final Color FG_TEXT = new Color(224, 232, 242);
    private static final Color FG_MUTED = new Color(150, 165, 185);
    private static final Color COL_EM = new Color(64, 205, 255);
    private static final Color COL_MECH = new Color(85, 220, 145);
    private static final Color COL_WR = new Color(245, 185, 65);
    private static final Color COL_AERO = new Color(245, 105, 92);

    private static final Color COL_BRAKE = new Color(188, 130, 255);

    private final PrismriverEngine engine;
    private final StudioSimulator sim;
    private final Runnable syncCallback, startAudio;
    private final PlatformCanvas canvas;

    private JSlider distSlider;
    private JLabel distLabel;
    private JPanel extTunerRow;

    public PlatformTestPanel(PrismriverEngine engine, StudioSimulator sim, Runnable syncCallback) {
        this(engine, sim, syncCallback, () -> {});
    }

    public PlatformTestPanel(PrismriverEngine engine, StudioSimulator sim, Runnable syncCallback, Runnable startAudio) {
        this.startAudio = startAudio;
        this.engine = engine;
        this.sim = sim;
        this.syncCallback = syncCallback;

        setLayout(new BorderLayout(0, 6));
        setBackground(BG_PANEL);
        setBorder(BorderFactory.createEmptyBorder(4, 4, 4, 4));

        this.canvas = new PlatformCanvas();
        add(canvas, BorderLayout.CENTER);
        add(buildControlStrip(), BorderLayout.SOUTH);
    }

    public void tickRepaint() {
        canvas.repaint();
    }

    public void activatePlatformMode() {
        sim.listenerType = ListenerType.EXTERIOR;
        sim.environmentType = EnvironmentType.STATION_PLATFORM;
        if (Math.abs(sim.listenerExtZ) > 12.0f || Math.abs(sim.listenerExtZ) < 2.5f) {
            sim.listenerExtZ = 5.0f;
        }
        if (distSlider != null) {
            distSlider.setValue(Math.round(Math.abs(sim.listenerExtZ) * 10.0f));
        }
        syncCallback.run();
    }

    public void rebuildExteriorTuners() {
        if (extTunerRow == null) return;
        extTunerRow.removeAll();
        VehiclePreset p = engine.getPreset();
        if (p == null) return;
        ExteriorLineSourceConfig c = p.exterior;

        extTunerRow.add(makeCompactTuner("低速VVVF", c.exteriorEmLowSpeedGain, 0.0f, 2.5f, 100, v -> c.exteriorEmLowSpeedGain = v));
        extTunerRow.add(makeCompactTuner("高速VVVF", c.exteriorEmHighSpeedFloor, 0.0f, 0.25f, 1000, v -> c.exteriorEmHighSpeedFloor = v));
        extTunerRow.add(makeCompactTuner("多普勒强度", c.exteriorDopplerStrength, 0.0f, 1.0f, 100, v -> c.exteriorDopplerStrength = v));
        extTunerRow.add(makeCompactTuner("车外气动", c.exteriorAeroGain, 0.5f, 8.0f, 100, v -> c.exteriorAeroGain = v));
        extTunerRow.add(makeCompactTuner("车外轮轨", c.exteriorWheelRailGain, 0.5f, 8.0f, 100, v -> c.exteriorWheelRailGain = v));
        extTunerRow.add(makeCompactTuner("车厢节拍", c.exteriorCarPassModulationDepth, 0.0f, 0.65f, 100, v -> c.exteriorCarPassModulationDepth = v));

        var bogie = p.getBogie(p.defaultPoweredBogieProfileRef);
        var brake = bogie == null ? null : p.getBrake(bogie.brakeProfileRef);
        if (brake != null && brake.type == BrakeAcousticProfile.Type.DISC) {
            extTunerRow.add(makeCompactTuner("刹车尖声", brake.squealGain, 0, Math.max(.12f, brake.squealGain),
                    1000, v -> brake.squealGain = v));
        }
        extTunerRow.revalidate();
        extTunerRow.repaint();
    }

    private JPanel buildControlStrip() {
        JPanel wrap = new JPanel(new GridBagLayout());
        wrap.setBackground(BG_PANEL);
        GridBagConstraints gc = new GridBagConstraints();
        gc.insets = new Insets(2, 3, 2, 3);
        gc.fill = GridBagConstraints.HORIZONTAL;
        gc.weightx = 1.0;

        // One-click platform tests and replay
        JPanel btnRow = new JPanel(new GridLayout(1, 0, 3, 0));
        btnRow.setOpaque(false);
        btnRow.add(makeScenarioBtn("出站起步", StudioSimulator.Scenario.PLATFORM_SERVICE_DEPART, new Color(38, 122, 86)));
        btnRow.add(makeScenarioBtn("常用进站", StudioSimulator.Scenario.PLATFORM_SERVICE_ARRIVAL, new Color(128, 94, 38)));
        btnRow.add(makeScenarioBtn("缓速进站", StudioSimulator.Scenario.PLATFORM_SLOW_ARRIVAL, new Color(128, 94, 38)));
        btnRow.add(makeScenarioBtn("进站快演", StudioSimulator.Scenario.PLATFORM_ARRIVE, new Color(138, 86, 42)));
        btnRow.add(makeScenarioBtn("低速45", StudioSimulator.Scenario.PLATFORM_LOW_PASS, new Color(46, 98, 156)));
        btnRow.add(makeScenarioBtn("中速180", StudioSimulator.Scenario.PLATFORM_MID_PASS, new Color(56, 84, 146)));
        btnRow.add(makeScenarioBtn("通过270", StudioSimulator.Scenario.PLATFORM_PASS_270, new Color(94, 88, 148)));
        btnRow.add(makeScenarioBtn("飞站350", StudioSimulator.Scenario.PLATFORM_HIGH_FLYBY, new Color(156, 68, 56)));
        btnRow.add(makeScenarioBtn("极速486", StudioSimulator.Scenario.PLATFORM_RECORD_FLYBY, new Color(172, 48, 64)));

        JButton replayBtn = makeBtn("重放场景", BG_CARD);
        replayBtn.setToolTipText("从起始位置重新听取通过、进站或出站全过程");
        replayBtn.addActionListener(e -> {
            sim.listenerType = ListenerType.EXTERIOR;
            if (sim.scenario.isArrival() || sim.scenario.isDeparture() || sim.scenario.isConstantSpeedPass()) {
                float distance = sim.listenerExtZ;
                var environment = sim.environmentType;
                sim.setScenario(sim.scenario);
                sim.listenerExtZ = distance;
                sim.environmentType = environment;
            } else sim.trainHeadX = sim.speedKmh < 80.0f ? -110.0f : (sim.speedKmh < 240.0f ? -260.0f : -360.0f);
            syncCallback.run();
        });
        btnRow.add(replayBtn);

        gc.gridx = 0; gc.gridy = 0; gc.gridwidth = 2;
        wrap.add(btnRow, gc);

        // Row 1: Platform edge distance slider + quick environment toggles
        JPanel distRow = new JPanel(new BorderLayout(8, 0));
        distRow.setOpaque(false);

        distLabel = new JLabel("站台距轨道中心: 5.0 m");
        distLabel.setForeground(FG_TEXT);
        distLabel.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 11));
        distLabel.setPreferredSize(new Dimension(145, 20));
        distRow.add(distLabel, BorderLayout.WEST);

        distSlider = new JSlider(25, 350, 50);
        distSlider.setOpaque(false);
        distSlider.addChangeListener(e -> {
            float meters = distSlider.getValue() * 0.1f;
            sim.listenerExtZ = meters;
            distLabel.setText(String.format("站台距轨道中心: %.1f m", meters));
        });
        distRow.add(distSlider, BorderLayout.CENTER);

        JPanel envBtns = new JPanel(new GridLayout(1, 0, 3, 0));
        JButton preview = makeBtn("刹车试听", new Color(113, 69, 165));
        preview.setToolTipText("启动音频，直接试听缓速进站最后 30 秒和停稳排气");
        preview.addActionListener(e -> {
            sim.setScenario(StudioSimulator.Scenario.PLATFORM_BRAKE_PREVIEW);
            distSlider.setValue(Math.round(sim.listenerExtZ * 10));
            sim.stepAndPublish(0);
            syncCallback.run();
            startAudio.run();
        });
        envBtns.add(preview);
        envBtns.setOpaque(false);
        envBtns.add(makeEnvBtn("站台雨棚", EnvironmentType.STATION_PLATFORM));
        envBtns.add(makeEnvBtn("高架桥", EnvironmentType.VIADUCT));
        envBtns.add(makeEnvBtn("旷野路基", EnvironmentType.OPEN_FIELD));
        distRow.add(envBtns, BorderLayout.EAST);

        gc.gridy = 1;
        wrap.add(distRow, gc);

        // Row 2: Dedicated Exterior Acoustic Algorithm Live Sliders
        extTunerRow = new JPanel(new GridLayout(1, 0, 4, 0));
        extTunerRow.setOpaque(false);
        rebuildExteriorTuners();
        gc.gridy = 2;
        wrap.add(extTunerRow, gc);

        return wrap;
    }

    private JButton makeScenarioBtn(String text, StudioSimulator.Scenario sc, Color bg) {
        JButton b = makeBtn(text, bg);
        b.setToolTipText(sc.label);
        b.addActionListener(e -> {
            sim.setScenario(sc);
            distSlider.setValue(Math.round(Math.abs(sim.listenerExtZ) * 10.0f));
            syncCallback.run();
        });
        return b;
    }

    private JButton makeEnvBtn(String text, EnvironmentType env) {
        JButton b = makeBtn(text, BG_CARD);
        b.addActionListener(e -> {
            sim.listenerType = ListenerType.EXTERIOR;
            sim.environmentType = env;
            syncCallback.run();
        });
        return b;
    }

    private interface FloatSetter { void set(float v); }

    private JPanel makeCompactTuner(String title, float initVal, float min, float max, int scale, FloatSetter setter) {
        JPanel p = new JPanel(new BorderLayout(0, 1));
        p.setBackground(BG_CARD);
        p.setBorder(BorderFactory.createEmptyBorder(3, 5, 2, 5));
        String fmt = scale >= 1000 ? "%s: %.3f" : "%s: %.2f";
        JLabel lbl = new JLabel(String.format(fmt, title, initVal));
        lbl.setForeground(FG_MUTED);
        lbl.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        JSlider sl = new JSlider(Math.round(min * scale), Math.round(max * scale),
                Math.max(Math.round(min * scale), Math.min(Math.round(max * scale), Math.round(initVal * scale))));
        sl.setOpaque(false);
        sl.setPreferredSize(new Dimension(60, 16));
        sl.addChangeListener(e -> {
            float v = sl.getValue() / (float) scale;
            setter.set(v);
            lbl.setText(String.format(fmt, title, v));
        });
        p.add(lbl, BorderLayout.NORTH);
        p.add(sl, BorderLayout.CENTER);
        return p;
    }

    private static JButton makeBtn(String text, Color bg) {
        JButton b = new JButton(text);
        b.setBackground(bg);
        b.setForeground(Color.WHITE);
        b.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 11));
        b.setMargin(new Insets(3, 3, 3, 3));
        b.setFocusPainted(false);
        b.setOpaque(true);
        b.setBorderPainted(false);
        b.setBorder(BorderFactory.createEmptyBorder(4, 6, 4, 6));
        return b;
    }

    private final class PlatformCanvas extends JPanel {
        private boolean dragging = false;

        PlatformCanvas() {
            setPreferredSize(new Dimension(620, 175));
            setMinimumSize(new Dimension(420, 145));
            setBackground(new Color(16, 20, 28));
            MouseAdapter ma = new MouseAdapter() {
                @Override
                public void mousePressed(MouseEvent e) {
                    dragging = true;
                    updateListenerFromPointer(e.getX(), e.getY());
                }

                @Override
                public void mouseDragged(MouseEvent e) {
                    if (dragging) updateListenerFromPointer(e.getX(), e.getY());
                }

                @Override
                public void mouseReleased(MouseEvent e) {
                    dragging = false;
                }
            };
            addMouseListener(ma);
            addMouseMotionListener(ma);
        }

        private void updateListenerFromPointer(int mx, int my) {
            int w = getWidth();
            int h = getHeight();
            float centerX = w * 0.5f;
            float trackY = h * 0.44f;
            float pxPerMeter = Math.max(0.75f, (w - 36.0f) / 620.0f);

            sim.listenerType = ListenerType.EXTERIOR;
            sim.listenerExtX = FastMath.clamp((mx - centerX) / pxPerMeter, -280.0f, 280.0f);
            float zMeters = FastMath.clamp((my - trackY) / (pxPerMeter * 4.0f), 2.5f, 35.0f);
            sim.listenerExtZ = zMeters;
            if (distSlider != null) {
                distSlider.setValue(Math.round(zMeters * 10.0f));
            }
            repaint();
        }

        @Override
        protected void paintComponent(Graphics g) {
            super.paintComponent(g);
            Graphics2D g2 = (Graphics2D) g;
            g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
            g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);

            int w = getWidth();
            int h = getHeight();
            float centerX = w * 0.5f;
            float trackY = h * 0.44f;
            float pxPerMeter = Math.max(0.75f, (w - 36.0f) / 620.0f);

            // Station platform concrete slab (south of track)
            int platTop = (int) (trackY + 12);
            int platBot = h - 30;
            int platLeft = (int) (centerX - 220 * pxPerMeter);
            int platW = (int) (440 * pxPerMeter);
            g2.setColor(new Color(38, 44, 56));
            g2.fillRect(platLeft, platTop, platW, Math.max(24, platBot - platTop));
            // Station canopy translucent roof edge
            g2.setColor(new Color(54, 66, 86, 150));
            g2.fillRect(platLeft + 10, platTop + 14, Math.max(20, platW - 20), Math.max(12, platBot - platTop - 18));
            // Yellow safety line along platform edge
            g2.setColor(new Color(245, 200, 48));
            g2.setStroke(new BasicStroke(2.2f));
            g2.drawLine(platLeft, platTop + 4, platLeft + platW, platTop + 4);
            g2.setStroke(new BasicStroke(1.0f));

            // Track ballast & steel rails
            g2.setColor(new Color(30, 35, 44));
            g2.fillRect(10, (int) trackY - 9, w - 20, 18);
            g2.setColor(new Color(105, 118, 136));
            g2.drawLine(10, (int) trackY - 3, w - 10, (int) trackY - 3);
            g2.drawLine(10, (int) trackY + 3, w - 10, (int) trackY + 3);

            // Draw passing 16-car CRH consist
            VehicleAcousticGraph graph = sim.getGraph();
            if (graph != null) {
                int n = graph.getCarriages().size();
                var topology = graph.getSnapshot();
                int carH = 14;
                RoundRectangle2D.Float coach = new RoundRectangle2D.Float();
                Rectangle2D.Float roof = new Rectangle2D.Float();
                for (int c = 0; c < n; c++) {
                    VehicleAcousticGraph.CarriageNode cn = graph.getCarriages().get(c);
                    float worldX = sim.trainHeadX - topology.centerFromHead[c];
                    float carW = Math.max(6, cn.lengthMeters * pxPerMeter - 1);
                    float sx = centerX + worldX * pxPerMeter - carW * .5f;
                    int sy = (int) trackY - carH / 2;
                    g2.setColor((c == 0 || c == n - 1) ? new Color(210, 224, 240) : new Color(75, 150, 220));
                    coach.setRoundRect(sx, sy, carW, carH, 4, 4);
                    g2.fill(coach);
                    if (sim.roofPantographsEnabled && cn.roofRaised) {
                        g2.setColor(new Color(255, 195, 65));
                        roof.setRect(sx + carW / 2 - 2, sy - 3, 4, 3);
                        g2.fill(roof);
                    }
                }
            }

            // Draw exterior finite line-source acoustic rays & Doppler color coding
            FiniteLineSource fls = engine.getExteriorLineSource();
            int lisSx = (int) (centerX + sim.listenerExtX * pxPerMeter);
            int lisSy = (int) FastMath.clamp(trackY + Math.abs(sim.listenerExtZ) * pxPerMeter * 4.0f, platTop + 6, platBot - 6);

            if (sim.listenerType == ListenerType.EXTERIOR) {
                Line2D.Float ray = new Line2D.Float();
                Ellipse2D.Float dot = new Ellipse2D.Float();
                int count = fls.getActiveLodSegments();
                for (int s = 0; s < count; s++) {
                    if (fls.vizSegWeight[s] <= 1.0e-4f) continue;
                    float segSx = centerX + (sim.trainHeadX + fls.vizOffsetFromNoseX[s]) * pxPerMeter;
                    int segSy = (int) trackY;
                    float dop = fls.vizSegDoppler[s];
                    Color col = dop >= 1.0f ? new Color(70, 215, 255, 180) : new Color(255, 110, 95, 180);
                    g2.setColor(new Color(col.getRed(), col.getGreen(), col.getBlue(), 60));
                    ray.setLine(segSx, segSy, lisSx, lisSy);
                    g2.draw(ray);
                    g2.setColor(col);
                    dot.setFrame(segSx - 3, segSy - 3, 6, 6);
                    g2.fill(dot);
                }
            }

            // Stationary listener standing on platform
            g2.setColor(new Color(95, 255, 165));
            g2.fillOval(lisSx - 6, lisSy - 6, 12, 12);
            g2.setColor(Color.WHITE);
            g2.drawOval(lisSx - 6, lisSy - 6, 12, 12);
            g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 11));
            g2.drawString(String.format("站台听音者 (距轨道 %.1fm)", Math.abs(sim.listenerExtZ)), lisSx + 10, lisSy + 4);

            // Top overlay status
            g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 11));
            g2.setColor(FG_TEXT);
            g2.drawString(String.format("站台测试  %.1f km/h  |  转矩 %+.1f%%  |  PWM %s  |  车外电磁传声系数 %.3f",
                    sim.speedKmh, sim.torqueNormalized * 100.0f,
                    PrismriverStudioApp.formatStageName(engine.getStats().activeModulationStage),
                    fls.vizExteriorEmSpeedWeight),
                    10, 16);

            // Relative bus peaks, not measured sound energy at the listener.
            int barX = 10;
            int barY = h - 22;
            int barW = w - 20;
            int barH = 14;
            float eEm = fls.vizExteriorEmPeak;
            float eMg = fls.vizExteriorMechGearPeak;
            float eWr = fls.vizExteriorWheelRailPeak;
            float eAe = fls.vizExteriorAeroPeak;
            float eBrake = engine.getStats().busPeaks[SourceBus.BRAKE.ordinal()];
            float total = eEm + eMg + eWr + eAe + eBrake;

            g2.setColor(new Color(22, 27, 36));
            g2.fillRoundRect(barX, barY, barW, barH, 4, 4);
            if (total > 1.0e-5f) {
                int wEm = Math.round(barW * (eEm / total));
                int wMg = Math.round(barW * (eMg / total));
                int wWr = Math.round(barW * (eWr / total));
                int wBrake = Math.round(barW * (eBrake / total));
                int wAe = Math.max(0, barW - wEm - wMg - wWr - wBrake);
                int cx = barX;
                g2.setColor(COL_EM);   g2.fillRect(cx, barY, wEm, barH); cx += wEm;
                g2.setColor(COL_MECH); g2.fillRect(cx, barY, wMg, barH); cx += wMg;
                g2.setColor(COL_WR);   g2.fillRect(cx, barY, wWr, barH); cx += wWr;
                g2.setColor(COL_AERO); g2.fillRect(cx, barY, wAe, barH); cx += wAe;
                g2.setColor(COL_BRAKE); g2.fillRect(cx, barY, wBrake, barH);
            }
            g2.setColor(new Color(65, 78, 98));
            g2.drawRoundRect(barX, barY, barW, barH, 4, 4);

            g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 10));
            g2.setColor(Color.WHITE);
            String barText = total > 1.0e-5f
                    ? String.format("相对峰值  VVVF %.0f%% | 机械 %.0f%% | 轮轨 %.0f%% | 气动 %.0f%% | 制动 %.0f%%",
                    100f * eEm / total, 100f * eMg / total, 100f * eWr / total, 100f * eAe / total, 100f * eBrake / total)
                    : "相对峰值（点击下方「刹车试听」直接听进站停车）";
            g2.drawString(barText, barX + 6, barY + 11);
        }
    }
}
