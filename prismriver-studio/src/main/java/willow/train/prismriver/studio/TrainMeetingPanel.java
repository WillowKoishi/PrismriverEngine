package willow.train.prismriver.studio;

import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.runtime.TrainMeetingCoupler;

import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JCheckBox;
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
import java.awt.geom.Arc2D;
import java.awt.geom.RoundRectangle2D;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;

/**
 * 独立「两车交会专场 (车内听音)」交互测试面板。
 * 提供：
 * 1. 双线高速铁路 2D 俯视交会动态视图（本车与对向来车双向运动、点击本车切换乘车车厢、头车压力波与窗侧声波可视化）
 * 2. 实时交会四维遥测条（交会压力波、侧壁湍流、对向透传、瞬时耳压）与相对交会速度/车厢脉动频率 HUD
 * 3. 6 组一键典型交会工况（300+300、350+350、隧道350+350、486+350、驾驶室交会、站内待避被越行）+ 立即交会按钮
 * 4. 本车/对向车速、线间距、交会侧(左/右窗)、对向编组(8/16编)、听音位(客室/驾驶室)及 6 项交会声学参数实时滑块
 */
public final class TrainMeetingPanel extends JPanel {

    private static final Color BG_PANEL = new Color(24, 29, 38);
    private static final Color BG_CARD = new Color(34, 41, 53);
    private static final Color FG_TEXT = new Color(224, 232, 242);
    private static final Color FG_MUTED = new Color(150, 165, 185);
    private static final Color COL_HOST = new Color(58, 170, 240);
    private static final Color COL_LISTENER = new Color(75, 225, 145);
    private static final Color COL_ONCOMING = new Color(242, 112, 76);
    private static final Color COL_PULSE = new Color(255, 195, 70);
    private static final Color COL_WAKE = new Color(245, 105, 92);
    private static final Color COL_TRANS = new Color(64, 205, 255);
    private static final Color COL_EAR = new Color(186, 134, 255);

    private final StudioSimulator hostSim;
    private final TrainMeetingSimulator meetingSim;
    private final TrainMeetingCoupler coupler;
    private final Runnable syncCallback;
    private final MeetingCanvas canvas;

    private JSlider hostSpeedSlider;
    private JLabel hostSpeedLabel;
    private JSlider oncSpeedSlider;
    private JLabel oncSpeedLabel;
    private JSlider spacingSlider;
    private JLabel spacingLabel;

    private JButton sideToggleBtn;
    private JButton carsToggleBtn;
    private JButton seatToggleBtn;
    private JButton envToggleBtn;
    private JCheckBox autoLoopCheck;
    private boolean syncingUi = false;

    public TrainMeetingPanel(StudioSimulator hostSim, TrainMeetingSimulator meetingSim,
                             TrainMeetingCoupler coupler, Runnable syncCallback) {
        this.hostSim = hostSim;
        this.meetingSim = meetingSim;
        this.coupler = coupler;
        this.syncCallback = syncCallback;

        setLayout(new BorderLayout(0, 5));
        setBackground(BG_PANEL);
        setBorder(BorderFactory.createEmptyBorder(4, 4, 4, 4));

        this.canvas = new MeetingCanvas();
        add(canvas, BorderLayout.CENTER);
        add(buildControlStrip(), BorderLayout.SOUTH);
    }

    public void tickRepaint() {
        canvas.repaint();
    }

    public void activateMeetingMode() {
        boolean wasActive = meetingSim.isActive();
        meetingSim.setActive(true);
        if (!wasActive && hostSim.speedKmh < 80.0f) {
            // Default to realistic 300+300 km/h viaduct meeting on first entry when host was crawling
            meetingSim.applyPreset(TrainMeetingSimulator.MeetingPreset.STANDARD_300);
        } else {
            if (hostSim.listenerType == ListenerType.EXTERIOR) {
                hostSim.listenerType = ListenerType.PASSENGER_CABIN;
            }
            meetingSim.triggerPassSoon(1.4f);
        }
        syncLocalControls();
        syncCallback.run();
    }

    public void deactivateMeetingMode() {
        meetingSim.setActive(false);
    }

    public void syncLocalControls() {
        if (hostSpeedSlider == null) return;
        syncingUi = true;
        try {
            int hs = Math.round(FastMath.clamp(hostSim.speedKmh, 0.0f, 486.0f));
            if (hostSpeedSlider.getValue() != hs) hostSpeedSlider.setValue(hs);
            hostSpeedLabel.setText(String.format("本车: %d km/h", hs));

            int os = Math.round(FastMath.clamp(meetingSim.oncomingSpeedKmh, 0.0f, 486.0f));
            if (oncSpeedSlider.getValue() != os) oncSpeedSlider.setValue(os);
            oncSpeedLabel.setText(String.format("对向: %d km/h", os));

            int sp = Math.round(FastMath.clamp(meetingSim.trackSpacingMeters * 10.0f, 42.0f, 120.0f));
            if (spacingSlider.getValue() != sp) spacingSlider.setValue(sp);
            spacingLabel.setText(String.format("线距: %.1fm", sp * 0.1f));

            sideToggleBtn.setText(meetingSim.passingSideSign < 0.0f ? "左窗交会" : "右窗交会");
            carsToggleBtn.setText(meetingSim.oncomingCarCount + "编来车");
            seatToggleBtn.setText(hostSim.listenerType == ListenerType.DRIVER_CAB ? "驾驶室" : ("客室" + (hostSim.listenerCarriageIndex + 1) + "车"));
            envToggleBtn.setText(shortEnvName(hostSim.environmentType));
            autoLoopCheck.setSelected(meetingSim.autoLoop);
        } finally {
            syncingUi = false;
        }
    }

    private JPanel buildControlStrip() {
        JPanel wrap = new JPanel(new GridBagLayout());
        wrap.setBackground(BG_PANEL);
        GridBagConstraints gc = new GridBagConstraints();
        gc.insets = new Insets(2, 3, 2, 3);
        gc.fill = GridBagConstraints.HORIZONTAL;
        gc.weightx = 1.0;

        // Row 0: 6 One-click passing scenarios + Immediate Trigger button
        JPanel presetRow = new JPanel(new GridLayout(1, 7, 4, 0));
        presetRow.setOpaque(false);
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.STANDARD_300, new Color(46, 98, 156)));
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.HIGH_350, new Color(56, 84, 150)));
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.TUNNEL_350, new Color(112, 68, 156)));
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.RECORD_486, new Color(168, 56, 62)));
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.CAB_350, new Color(42, 118, 108)));
        presetRow.add(makePresetBtn(TrainMeetingSimulator.MeetingPreset.STATION_PASS, new Color(138, 90, 42)));

        JButton triggerBtn = makeBtn("立即交会", new Color(36, 134, 86));
        triggerBtn.setToolTipText("立刻在前方约 1.2 秒处生成对向高速来车");
        triggerBtn.addActionListener(e -> {
            meetingSim.setActive(true);
            meetingSim.triggerPassSoon(1.2f);
            syncCallback.run();
        });
        presetRow.add(triggerBtn);

        gc.gridx = 0; gc.gridy = 0; gc.gridwidth = 2;
        wrap.add(presetRow, gc);

        // Row 1: Host speed, Oncoming speed, Track spacing + Quick toggles
        JPanel kinRow = new JPanel(new GridBagLayout());
        kinRow.setOpaque(false);
        GridBagConstraints kgc = new GridBagConstraints();
        kgc.insets = new Insets(0, 2, 0, 2);
        kgc.fill = GridBagConstraints.HORIZONTAL;

        // Host speed mini-card
        JPanel hostSpdCard = new JPanel(new BorderLayout(0, 1));
        hostSpdCard.setBackground(BG_CARD);
        hostSpdCard.setBorder(BorderFactory.createEmptyBorder(2, 5, 2, 5));
        hostSpeedLabel = new JLabel("本车: 300 km/h");
        hostSpeedLabel.setForeground(COL_HOST);
        hostSpeedLabel.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 10));
        hostSpeedSlider = new JSlider(0, 486, 300);
        hostSpeedSlider.setOpaque(false);
        hostSpeedSlider.setPreferredSize(new Dimension(78, 16));
        hostSpeedSlider.addChangeListener(e -> {
            if (syncingUi) return;
            float v = hostSpeedSlider.getValue();
            hostSim.scenario = StudioSimulator.Scenario.MANUAL;
            hostSim.manualAccelMps2 = 0.0f;
            hostSim.speedKmh = v;
            if (v > 1.0f && hostSim.tractionMode == TractionMode.OFF) {
                hostSim.tractionMode = TractionMode.TRACTION;
                hostSim.torqueNormalized = 0.56f;
            }
            hostSpeedLabel.setText(String.format("本车: %d km/h", (int) v));
            syncCallback.run();
        });
        hostSpdCard.add(hostSpeedLabel, BorderLayout.NORTH);
        hostSpdCard.add(hostSpeedSlider, BorderLayout.CENTER);

        // Oncoming speed mini-card
        JPanel oncSpdCard = new JPanel(new BorderLayout(0, 1));
        oncSpdCard.setBackground(BG_CARD);
        oncSpdCard.setBorder(BorderFactory.createEmptyBorder(2, 5, 2, 5));
        oncSpeedLabel = new JLabel("对向: 300 km/h");
        oncSpeedLabel.setForeground(COL_ONCOMING);
        oncSpeedLabel.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 10));
        oncSpeedSlider = new JSlider(0, 486, 300);
        oncSpeedSlider.setOpaque(false);
        oncSpeedSlider.setPreferredSize(new Dimension(78, 16));
        oncSpeedSlider.addChangeListener(e -> {
            if (syncingUi) return;
            float v = oncSpeedSlider.getValue();
            meetingSim.oncomingSpeedKmh = v;
            oncSpeedLabel.setText(String.format("对向: %d km/h", (int) v));
        });
        oncSpdCard.add(oncSpeedLabel, BorderLayout.NORTH);
        oncSpdCard.add(oncSpeedSlider, BorderLayout.CENTER);

        // Track spacing mini-card
        JPanel spCard = new JPanel(new BorderLayout(0, 1));
        spCard.setBackground(BG_CARD);
        spCard.setBorder(BorderFactory.createEmptyBorder(2, 5, 2, 5));
        spacingLabel = new JLabel("线距: 5.0m");
        spacingLabel.setForeground(FG_MUTED);
        spacingLabel.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        spacingSlider = new JSlider(42, 120, 50);
        spacingSlider.setOpaque(false);
        spacingSlider.setPreferredSize(new Dimension(64, 16));
        spacingSlider.addChangeListener(e -> {
            if (syncingUi) return;
            float m = spacingSlider.getValue() * 0.1f;
            meetingSim.trackSpacingMeters = m;
            spacingLabel.setText(String.format("线距: %.1fm", m));
        });
        spCard.add(spacingLabel, BorderLayout.NORTH);
        spCard.add(spacingSlider, BorderLayout.CENTER);

        // Quick toggle buttons
        JPanel toggles = new JPanel(new GridLayout(1, 5, 3, 0));
        toggles.setOpaque(false);

        sideToggleBtn = makeBtn("左窗交会", BG_CARD);
        sideToggleBtn.setToolTipText("切换对向列车从本车左侧或右侧轨道高速交会");
        sideToggleBtn.addActionListener(e -> {
            meetingSim.passingSideSign = (meetingSim.passingSideSign < 0.0f) ? 1.0f : -1.0f;
            syncLocalControls();
        });

        carsToggleBtn = makeBtn("16编来车", BG_CARD);
        carsToggleBtn.setToolTipText("切换对向列车为 8 编组 (200m) 或 16 编组 (400m)");
        carsToggleBtn.addActionListener(e -> {
            meetingSim.setOncomingCarCount(meetingSim.oncomingCarCount == 16 ? 8 : 16);
            syncLocalControls();
        });

        seatToggleBtn = makeBtn("客室5车", BG_CARD);
        seatToggleBtn.setToolTipText("在客室与驾驶室之间切换（也可直接点击上方本车车厢）");
        seatToggleBtn.addActionListener(e -> {
            hostSim.listenerType = (hostSim.listenerType == ListenerType.DRIVER_CAB)
                    ? ListenerType.PASSENGER_CABIN : ListenerType.DRIVER_CAB;
            syncLocalControls();
            syncCallback.run();
        });

        envToggleBtn = makeBtn("高架桥", BG_CARD);
        envToggleBtn.setToolTipText("循环切换交会环境：高架桥 -> 隧道 -> 声屏障 -> 旷野");
        envToggleBtn.addActionListener(e -> {
            hostSim.environmentType = switch (hostSim.environmentType) {
                case VIADUCT -> EnvironmentType.TUNNEL;
                case TUNNEL -> EnvironmentType.NOISE_BARRIER;
                case NOISE_BARRIER -> EnvironmentType.OPEN_FIELD;
                default -> EnvironmentType.VIADUCT;
            };
            syncLocalControls();
            syncCallback.run();
        });

        autoLoopCheck = new JCheckBox("循环", true);
        autoLoopCheck.setOpaque(false);
        autoLoopCheck.setForeground(FG_TEXT);
        autoLoopCheck.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 11));
        autoLoopCheck.addActionListener(e -> meetingSim.autoLoop = autoLoopCheck.isSelected());

        toggles.add(sideToggleBtn);
        toggles.add(carsToggleBtn);
        toggles.add(seatToggleBtn);
        toggles.add(envToggleBtn);
        toggles.add(autoLoopCheck);

        kgc.gridx = 0; kgc.weightx = 0.22; kinRow.add(hostSpdCard, kgc);
        kgc.gridx = 1; kgc.weightx = 0.22; kinRow.add(oncSpdCard, kgc);
        kgc.gridx = 2; kgc.weightx = 0.16; kinRow.add(spCard, kgc);
        kgc.gridx = 3; kgc.weightx = 0.40; kinRow.add(toggles, kgc);

        gc.gridy = 1;
        wrap.add(kinRow, gc);

        // Row 2: 6 Live In-Cabin Passing Acoustics Sliders
        JPanel tunerRow = new JPanel(new GridLayout(1, 6, 4, 0));
        tunerRow.setOpaque(false);
        tunerRow.add(makeCompactTuner("车体隔声", coupler.cabinInsulationCutoffHz, 350.0f, 3000.0f, 1, "Hz",
                v -> coupler.cabinInsulationCutoffHz = v));
        tunerRow.add(makeCompactTuner("对向透传", coupler.oncomingTransmissionGain, 0.0f, 1.4f, 100, "",
                v -> coupler.oncomingTransmissionGain = v));
        tunerRow.add(makeCompactTuner("交会压力波", coupler.pressureWaveGain, 0.0f, 2.0f, 100, "",
                v -> coupler.pressureWaveGain = v));
        tunerRow.add(makeCompactTuner("侧壁气流", coupler.sidewallWakeGain, 0.0f, 2.0f, 100, "",
                v -> coupler.sidewallWakeGain = v));
        tunerRow.add(makeCompactTuner("车厢节拍", coupler.carGapFlutterDepth, 0.0f, 0.80f, 100, "",
                v -> coupler.carGapFlutterDepth = v));
        tunerRow.add(makeCompactTuner("交会耳压", coupler.passingEarPressureDepth, 0.0f, 1.0f, 100, "",
                v -> coupler.passingEarPressureDepth = v));

        gc.gridy = 2;
        wrap.add(tunerRow, gc);

        return wrap;
    }

    private JButton makePresetBtn(TrainMeetingSimulator.MeetingPreset preset, Color bg) {
        JButton b = makeBtn(preset.label, bg);
        b.setToolTipText(String.format("%s | 本车 %.0f + 对向 %.0f = %.0f km/h",
                preset.label, preset.hostSpeedKmh, preset.oncomingSpeedKmh,
                preset.hostSpeedKmh + preset.oncomingSpeedKmh));
        b.addActionListener(e -> {
            meetingSim.applyPreset(preset);
            syncLocalControls();
            syncCallback.run();
        });
        return b;
    }

    private interface FloatSetter { void set(float v); }

    private JPanel makeCompactTuner(String title, float initVal, float min, float max,
                                    int scale, String unit, FloatSetter setter) {
        JPanel p = new JPanel(new BorderLayout(0, 1));
        p.setBackground(BG_CARD);
        p.setBorder(BorderFactory.createEmptyBorder(2, 5, 2, 5));
        JLabel lbl = new JLabel(formatTunerLabel(title, initVal, scale, unit));
        lbl.setForeground(FG_MUTED);
        lbl.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 10));
        int minI = Math.round(min * scale);
        int maxI = Math.round(max * scale);
        int initI = Math.max(minI, Math.min(maxI, Math.round(initVal * scale)));
        JSlider sl = new JSlider(minI, maxI, initI);
        sl.setOpaque(false);
        sl.setPreferredSize(new Dimension(56, 15));
        sl.addChangeListener(e -> {
            float v = sl.getValue() / (float) scale;
            setter.set(v);
            lbl.setText(formatTunerLabel(title, v, scale, unit));
        });
        p.add(lbl, BorderLayout.NORTH);
        p.add(sl, BorderLayout.CENTER);
        return p;
    }

    private static String formatTunerLabel(String title, float val, int scale, String unit) {
        if (scale == 1) {
            return String.format("%s: %.0f%s", title, val, unit);
        }
        return String.format("%s: %.2f%s", title, val, unit);
    }

    private static String shortEnvName(EnvironmentType e) {
        if (e == null) return "高架桥";
        return switch (e) {
            case VIADUCT -> "高架桥";
            case TUNNEL -> "隧道";
            case NOISE_BARRIER -> "声屏障";
            case STATION_PLATFORM -> "站台";
            case OPEN_FIELD -> "旷野";
        };
    }

    private static JButton makeBtn(String text, Color bg) {
        JButton b = new JButton(text);
        b.setBackground(bg);
        b.setForeground(Color.WHITE);
        b.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 11));
        b.setFocusPainted(false);
        b.setOpaque(true);
        b.setBorderPainted(false);
        b.setBorder(BorderFactory.createEmptyBorder(4, 5, 4, 5));
        return b;
    }

    /**
     * 2D top-down dual-track high-speed meeting animation canvas anchored on the host listener's carriage.
     */
    private final class MeetingCanvas extends JPanel {

        MeetingCanvas() {
            setPreferredSize(new Dimension(620, 152));
            setMinimumSize(new Dimension(420, 130));
            setBackground(new Color(15, 19, 27));
            addMouseListener(new MouseAdapter() {
                @Override
                public void mouseClicked(MouseEvent e) {
                    selectHostCarriageAt(e.getX(), e.getY());
                }
            });
        }

        private void selectHostCarriageAt(int mx, int my) {
            int w = getWidth();
            int h = getHeight();
            float centerX = w * 0.5f;
            float hostTrackY = (meetingSim.passingSideSign < 0.0f) ? h * 0.58f : h * 0.36f;
            if (Math.abs(my - hostTrackY) > 22) return;

            float pxPerMeter = Math.max(0.68f, (w - 36.0f) / 760.0f);
            int hostCars = hostSim.getGraph() != null ? hostSim.getGraph().getCarriages().size() : 16;
            int curCar = (hostSim.listenerType == ListenerType.DRIVER_CAB)
                    ? 0 : Math.max(0, Math.min(hostCars - 1, hostSim.listenerCarriageIndex));

            var layout = hostSim.getGraph().getSnapshot();
            float relMeters = (mx - centerX) / pxPerMeter;
            float fromHead = layout.centerFromHead[curCar] - relMeters;
            int clickedCar = fromHead < 0 ? -1 : 0;
            while (clickedCar >= 0 && clickedCar < hostCars &&
                    fromHead > layout.centerFromHead[clickedCar] + .5f * layout.carriageLengths[clickedCar]) clickedCar++;
            if (clickedCar >= 0 && clickedCar < hostCars) {
                hostSim.listenerType = ListenerType.PASSENGER_CABIN;
                hostSim.listenerCarriageIndex = clickedCar;
                syncLocalControls();
                syncCallback.run();
                repaint();
            }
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
            float pxPerMeter = Math.max(0.68f, (w - 36.0f) / 760.0f);

            boolean oncOnLeft = meetingSim.passingSideSign < 0.0f; // top of screen = left side of +X travel
            float spacingPx = FastMath.clamp(meetingSim.trackSpacingMeters * 4.4f, 20.0f, 44.0f);
            float midY = h * 0.48f;
            float hostY = oncOnLeft ? (midY + spacingPx * 0.5f) : (midY - spacingPx * 0.5f);
            float oncY = oncOnLeft ? (midY - spacingPx * 0.5f) : (midY + spacingPx * 0.5f);

            // Environment corridor backdrop
            EnvironmentType env = hostSim.environmentType != null ? hostSim.environmentType : EnvironmentType.VIADUCT;
            int deckTop = (int) (Math.min(hostY, oncY) - 18);
            int deckH = (int) (spacingPx + 36);
            if (env == EnvironmentType.TUNNEL) {
                g2.setColor(new Color(22, 22, 32));
                g2.fillRect(0, deckTop - 8, w, deckH + 16);
                g2.setColor(new Color(98, 72, 138, 170));
                g2.setStroke(new BasicStroke(2.2f));
                g2.drawLine(0, deckTop - 8, w, deckTop - 8);
                g2.drawLine(0, deckTop + deckH + 8, w, deckTop + deckH + 8);
            } else if (env == EnvironmentType.VIADUCT) {
                g2.setColor(new Color(30, 36, 48));
                g2.fillRect(0, deckTop, w, deckH);
                g2.setColor(new Color(72, 86, 108));
                g2.setStroke(new BasicStroke(1.5f));
                g2.drawLine(0, deckTop, w, deckTop);
                g2.drawLine(0, deckTop + deckH, w, deckTop + deckH);
            } else if (env == EnvironmentType.NOISE_BARRIER) {
                g2.setColor(new Color(28, 35, 45));
                g2.fillRect(0, deckTop, w, deckH);
                g2.setColor(new Color(92, 148, 175, 190));
                g2.setStroke(new BasicStroke(2.2f));
                g2.drawLine(0, deckTop, w, deckTop);
                g2.drawLine(0, deckTop + deckH, w, deckTop + deckH);
            }

            // Dual parallel rails
            g2.setColor(new Color(78, 90, 108));
            g2.setStroke(new BasicStroke(1.2f));
            g2.drawLine(0, (int) hostY - 4, w, (int) hostY - 4);
            g2.drawLine(0, (int) hostY + 4, w, (int) hostY + 4);
            g2.drawLine(0, (int) oncY - 4, w, (int) oncY - 4);
            g2.drawLine(0, (int) oncY + 4, w, (int) oncY + 4);

            // Track centerline distance callout
            g2.setColor(new Color(120, 136, 158, 140));
            g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 9));
            g2.drawString(String.format("线距 %.1fm", meetingSim.trackSpacingMeters), 10, (int) midY + 3);

            // === Draw Host Train A (moving right ->, listener centered at centerX) ===
            int hostCars = hostSim.getGraph() != null ? hostSim.getGraph().getCarriages().size() : 16;
            int lisCar = (hostSim.listenerType == ListenerType.DRIVER_CAB)
                    ? 0 : Math.max(0, Math.min(hostCars - 1, hostSim.listenerCarriageIndex));
            var layout = hostSim.getGraph().getSnapshot();
            int carH = 12;

            for (int c = 0; c < hostCars; c++) {
                float carW = layout.carriageLengths[c] * pxPerMeter;
                float relCenterM = layout.centerFromHead[lisCar] - layout.centerFromHead[c];
                int x = Math.round(centerX + relCenterM * pxPerMeter - carW * 0.5f);
                int cw = Math.max(4, Math.round(carW) - 1);
                boolean isLis = (c == lisCar);
                g2.setColor(isLis ? COL_LISTENER : COL_HOST);
                g2.fillRoundRect(x, (int) hostY - carH / 2, cw, carH, 3, 3);
                if (isLis) {
                    g2.setColor(Color.WHITE);
                    g2.setStroke(new BasicStroke(1.5f));
                    g2.drawRoundRect(x, (int) hostY - carH / 2, cw, carH, 3, 3);
                }
            }
            // Host nose direction arrow (->)
            float hostNoseX = centerX + layout.centerFromHead[lisCar] * pxPerMeter;
            g2.setColor(new Color(145, 220, 255));
            g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 10));
            g2.drawString("本车 ->", Math.min(w - 52, Math.max(8, (int) hostNoseX + 4)), (int) hostY + 4);

            // === Draw Oncoming Train B (moving left <- on adjacent track) ===
            int oncCars = meetingSim.oncomingCarCount;
            float oncHeadRelM = meetingSim.oncomingHeadRelX;
            RoundRectangle2D.Float coach = new RoundRectangle2D.Float();
            for (int c = 0; c < oncCars; c++) {
                float carW = meetingSim.topology().carriageLengths[c] * pxPerMeter;
                float relCenterM = oncHeadRelM + meetingSim.topology().centerFromHead[c];
                float x = centerX + relCenterM * pxPerMeter - carW * .5f;
                if (x + carW < -20 || x > w + 20) continue;
                float cw = Math.max(4, carW - 1);
                g2.setColor(c == 0 ? new Color(255, 142, 74) : COL_ONCOMING);
                coach.setRoundRect(x, oncY - carH * .5f, cw, carH, 3, 3);
                g2.fill(coach);
            }
            float oncNosePx = centerX + oncHeadRelM * pxPerMeter;
            if (oncNosePx > -40 && oncNosePx < w + 40) {
                // Aerodynamic bow pressure wave arcs ahead of oncoming nose
                float vRelNorm = FastMath.clamp(meetingSim.getRelativeSpeedKmh() / 650.0f, 0.15f, 1.3f);
                int alpha = Math.min(220, Math.round(160 * vRelNorm));
                g2.setColor(new Color(255, 195, 85, alpha));
                g2.setStroke(new BasicStroke(1.6f));
                g2.draw(new Arc2D.Float(oncNosePx - 14, oncY - 12, 20, 24, 115, 130, Arc2D.OPEN));
                g2.setColor(new Color(255, 145, 85, alpha / 2));
                g2.draw(new Arc2D.Float(oncNosePx - 22, oncY - 18, 28, 36, 120, 120, Arc2D.OPEN));

                g2.setColor(new Color(255, 175, 115));
                g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 10));
                g2.drawString("<- 对向", Math.max(6, Math.min(w - 48, oncNosePx - 44)), (int) oncY + 4);
            }

            // Visual pressure-wave impact flash ring around listener carriage during head/tail pulse
            float pulseLv = coupler.vizPressurePulseLevel;
            if (pulseLv > 0.04f) {
                int r = Math.round(14 + pulseLv * 24);
                int a = Math.min(230, Math.round(pulseLv * 220));
                g2.setColor(new Color(255, 200, 75, a));
                g2.setStroke(new BasicStroke(2.2f));
                g2.drawOval((int) centerX - r, (int) hostY - r, r * 2, r * 2);
            }

            // Listener marker pin
            g2.setColor(COL_LISTENER);
            g2.fillOval((int) centerX - 3, (int) hostY - 3, 6, 6);

            // === Top HUD: Relative Speed, Phase Badge, Distance / Flutter Hz ===
            g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 11));
            g2.setColor(FG_TEXT);
            float vRelKmh = meetingSim.getRelativeSpeedKmh();
            String hudLeft = String.format("两车交会 [车内%s] | 相对速度 %.1f km/h (本车 %.0f + 对向 %.0f)",
                    hostSim.listenerType == ListenerType.DRIVER_CAB ? "驾驶室" : ("客室" + (lisCar + 1) + "车"),
                    vRelKmh, hostSim.speedKmh, meetingSim.oncomingSpeedKmh);
            g2.drawString(hudLeft, 10, 16);

            String phase = coupler.vizPhaseLabel != null ? coupler.vizPhaseLabel : "等待交会";
            boolean alertPhase = phase.contains("冲击") || phase.contains("并行");
            g2.setColor(alertPhase ? COL_PULSE : COL_TRANS);
            float gapHz = coupler.vizCarGapHz;
            String hudRight;
            if (gapHz > 0.2f) {
                hudRight = String.format("%s | 车厢脉动 %.1f Hz", phase, gapHz);
            } else if (oncHeadRelM > 0.0f && vRelKmh > 1.0f) {
                float eta = oncHeadRelM / (vRelKmh / 3.6f);
                hudRight = String.format("%s | 距头车交会 +%.0fm (%.1fs)", phase, oncHeadRelM, eta);
            } else {
                hudRight = phase;
            }
            int rw = g2.getFontMetrics().stringWidth(hudRight);
            g2.drawString(hudRight, Math.max(10, w - rw - 10), 16);

            // === Bottom HUD: 4 Real-Time Passing Telemetry Meters ===
            int barY = h - 18;
            int barH = 11;
            int pad = 10;
            int gap = 8;
            int bw = Math.max(60, (w - pad * 2 - gap * 3) / 4);
            drawMeter(g2, pad, barY, bw, barH, "交会压力波", coupler.vizPressurePulseLevel, COL_PULSE);
            drawMeter(g2, pad + (bw + gap), barY, bw, barH, "侧壁湍流", coupler.vizWakeLevel, COL_WAKE);
            drawMeter(g2, pad + (bw + gap) * 2, barY, bw, barH, "对向透传", coupler.vizOncomingAudioLevel, COL_TRANS);
            drawMeter(g2, pad + (bw + gap) * 3, barY, bw, barH, "瞬时耳压", coupler.vizEarPressureLevel, COL_EAR);
        }

        private void drawMeter(Graphics2D g2, int x, int y, int w, int h, String label, float level, Color col) {
            float cl = FastMath.clamp(level, 0.0f, 1.0f);
            g2.setColor(new Color(24, 30, 40));
            g2.fillRoundRect(x, y, w, h, 3, 3);
            int fw = Math.round(cl * (w - 2));
            if (fw > 0) {
                g2.setColor(col);
                g2.fillRoundRect(x + 1, y + 1, fw, h - 2, 2, 2);
            }
            g2.setColor(new Color(55, 66, 82));
            g2.setStroke(new BasicStroke(1.0f));
            g2.drawRoundRect(x, y, w, h, 3, 3);

            g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 9));
            g2.setColor(FG_TEXT);
            g2.drawString(String.format("%s %d%%", label, Math.round(cl * 100.0f)), x + 5, y + h - 2);
        }
    }
}
