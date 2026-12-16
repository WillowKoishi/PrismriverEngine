package willow.train.prismriver.studio;

import willow.train.prismriver.api.AudioConfig;
import willow.train.prismriver.api.DopplerMode;
import willow.train.prismriver.api.EnvironmentType;
import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.api.ModulationMode;
import willow.train.prismriver.api.OutputMode;
import willow.train.prismriver.api.Provenance;
import willow.train.prismriver.api.SourceBus;
import willow.train.prismriver.api.TractionMode;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.profile.AerodynamicAcousticProfile;
import willow.train.prismriver.profile.AmbientAcousticProfile;
import willow.train.prismriver.profile.CarbodyAcousticProfile;
import willow.train.prismriver.profile.GearboxAcousticProfile;
import willow.train.prismriver.profile.MechanicalAcousticProfile;
import willow.train.prismriver.profile.ModulationStageProfile;
import willow.train.prismriver.profile.MotorAcousticProfile;
import willow.train.prismriver.profile.ProfileLoader;
import willow.train.prismriver.profile.ResonancePeakProfile;
import willow.train.prismriver.profile.TuningProfile;
import willow.train.prismriver.profile.VehiclePreset;
import willow.train.prismriver.profile.WheelRailAcousticProfile;
import willow.train.prismriver.runtime.PrismriverEngine;
import willow.train.prismriver.runtime.RenderStats;
import willow.train.prismriver.runtime.TrainMeetingCoupler;
import willow.train.prismriver.runtime.WavExporter;

import javax.swing.BorderFactory;
import javax.swing.Box;
import javax.swing.BoxLayout;
import javax.swing.DefaultListCellRenderer;
import javax.swing.JButton;
import javax.swing.JCheckBox;
import javax.swing.JComboBox;
import javax.swing.JFileChooser;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JList;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JProgressBar;
import javax.swing.JScrollPane;
import javax.swing.JSeparator;
import javax.swing.JSlider;
import javax.swing.JSpinner;
import javax.swing.JTabbedPane;
import javax.swing.JTextArea;
import javax.swing.ScrollPaneConstants;
import javax.swing.Scrollable;
import javax.swing.SpinnerNumberModel;
import javax.swing.SwingUtilities;
import javax.swing.Timer;
import javax.swing.UIManager;
import javax.swing.border.TitledBorder;
import javax.swing.filechooser.FileNameExtensionFilter;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Component;
import java.awt.Dimension;
import java.awt.FlowLayout;
import java.awt.Font;
import java.awt.GraphicsEnvironment;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.GridLayout;
import java.awt.Insets;
import java.awt.Rectangle;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.io.IOException;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;
import java.util.function.Function;

/**
 * 跨平台（Windows / macOS）PrismriverEngine 列车参数化音频调试台（全中文 GUI）。
 * 支持实时交互调试 VVVF 电磁、电机机械、齿轮箱、轮轨（含曲线轮缘啸叫）、气动风噪（车体/转向架/受电弓与头尾压力波）、
 * 客室空调辅助、环境声景（旷野/高架/声屏障/隧道）、空压机、过道岔、受电弓电弧及隧道耳压阻尼感。
 */
public final class PrismriverStudioApp extends JFrame {

    private static final Color BG_DARK = new Color(20, 24, 31);
    private static final Color BG_PANEL = new Color(28, 33, 43);
    private static final Color BG_CARD = new Color(34, 41, 53);
    private static final Color FG_TEXT = new Color(224, 232, 242);
    private static final Color FG_MUTED = new Color(148, 162, 182);
    private static final Color ACCENT_CYAN = new Color(64, 200, 255);
    private static final Color ACCENT_AMBER = new Color(245, 185, 65);
    private static final Color ACCENT_GREEN = new Color(85, 220, 145);

    private static final String CJK_FONT_FAMILY = detectBestCjkFont();

    private static String detectBestCjkFont() {
        try {
            Set<String> available = new HashSet<>(Arrays.asList(
                    GraphicsEnvironment.getLocalGraphicsEnvironment().getAvailableFontFamilyNames()));
            String[] preferred = {
                    "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC",
                    "Noto Sans CJK SC", "Source Han Sans SC", "SimHei", "Dialog"
            };
            for (String f : preferred) {
                if (available.contains(f)) return f;
            }
        } catch (Throwable ignored) {}
        return Font.SANS_SERIF;
    }

    public static Font uiFont(int style, int size) {
        return new Font(CJK_FONT_FAMILY, style, size);
    }

    private final PrismriverEngine engine;
    private final PrismriverEngine oncomingEngine;
    private final TrainMeetingCoupler meetingCoupler;
    private final StudioSimulator simulator;
    private final TrainMeetingSimulator meetingSimulator;
    private final JavaSoundOutput soundOutput;

    private final TrackVisualizerPanel trackPanel;
    private final PlatformTestPanel platformTestPanel;
    private final TrainMeetingPanel meetingPanel;
    private final SpectrumPanel spectrumPanel;
    private final SystemMonitorPanel systemMonitorPanel;
    private JTabbedPane centerTopTabs;

    private JButton playStopBtn;
    private JComboBox<OutputMode> outputModeBox;
    private JComboBox<DopplerMode> dopplerModeBox;
    private JComboBox<ListenerType> listenerTypeBox;
    private JComboBox<EnvironmentType> envTypeBox;
    private final VehiclePreset[] builtins;
    private JComboBox<VehiclePreset> formationBox;
    private JSpinner heightSpinner;
    private JSlider windSlider;
    private JComboBox<StudioSimulator.Scenario> scenarioBox;
    private JCheckBox mixedChk, slipChk;
    private JComboBox<TractionMode> tractionModeBox;

    private JSlider speedSlider;
    private JSpinner speedSpinner;
    private JSlider accelSlider;
    private JLabel accelReadout;
    private JSpinner speedLimitSpinner;
    private JSlider torqueSlider;
    private JLabel torqueReadout;
    private JSlider fluxSlider;
    private JSlider masterVolSlider;
    private JLabel stageBadge;
    private JLabel provenanceBanner;
    private JLabel statusLabel;

    private final JProgressBar[] busMeters = new JProgressBar[SourceBus.COUNT];
    private final JPanel eqReverbTunerPanel = new ScrollableColumnPanel();
    private final JPanel pwmTunerPanel = new ScrollableColumnPanel();
    private final JPanel aeroAmbTunerPanel = new ScrollableColumnPanel();
    private final JPanel mechEventsTunerPanel = new ScrollableColumnPanel();
    private final JTextArea provenanceArea = new JTextArea();

    private boolean updatingUiFromSim = false;
    private long lastTickNanos, lastControlsNanos, lastMeterNanos;

    // Load a fresh preset so editing or exporting the comparison cannot change
    // the original program. Neither the curve nor its switch points are verified.
    static VehiclePreset carrierComparison(String name) throws IOException {
        var p = ProfileLoader.loadBuiltin(name);
        p.id += "_carrier_trial";
        p.displayName = (p.defaultCars == 8 ? "380A · 8 辆" : "380AL · 16 辆") + " · 变载波试验";
        var bogie = p.getBogie(p.defaultPoweredBogieProfileRef);
        var motor = p.getMotor(bogie.motorProfileRef);
        var low = motor.modulationStages.get(0);
        var mid = motor.modulationStages.get(1);
        low.id = "trial_async_ramp";
        low.carrierRamp = new ModulationStageProfile.CarrierRamp(11, 30, 800);
        mid.id = "trial_async_plateau";
        mid.annotatedCarrierHz = 800;
        low.provenanceNote = mid.provenanceNote = "Estimated comparison only. "
                + "400 to 800 Hz at 11 to 30 Hz stator frequency, then 800 Hz. No controller data.";
        p.notes += " " + low.provenanceNote;
        return p;
    }

    public PrismriverStudioApp() throws IOException {
        super("PrismriverEngine 列车声学调试台 v0.3.0 (Windows / macOS)");
        builtins = new VehiclePreset[]{ProfileLoader.loadBuiltin("crh380a"), ProfileLoader.loadBuiltin("crh380al"),
                carrierComparison("crh380a"), carrierComparison("crh380al")};
        VehiclePreset preset = builtins[0];
        VehicleAcousticGraph graph = VehicleAcousticGraph.buildFormation(preset);

        this.engine = new PrismriverEngine(AudioConfig.defaults(), preset, graph, 1001L);
        VehicleAcousticGraph oncomingGraph = VehicleAcousticGraph.buildFormation(preset);
        this.oncomingEngine = new PrismriverEngine(AudioConfig.defaults(), preset, oncomingGraph, 2002L);
        this.meetingCoupler = new TrainMeetingCoupler(engine, oncomingEngine);
        this.simulator = new StudioSimulator(engine, graph);
        this.meetingSimulator = new TrainMeetingSimulator(simulator, oncomingEngine, oncomingGraph, meetingCoupler);
        this.soundOutput = new JavaSoundOutput(meetingCoupler);

        this.trackPanel = new TrackVisualizerPanel(engine, simulator);
        this.platformTestPanel = new PlatformTestPanel(engine, simulator, this::syncControlsFromSim, () -> {
            if (!soundOutput.isRunning()) toggleAudio();
        });
        this.meetingPanel = new TrainMeetingPanel(simulator, meetingSimulator, meetingCoupler, this::syncControlsFromSim);
        this.spectrumPanel = new SpectrumPanel(engine);
        this.systemMonitorPanel = new SystemMonitorPanel(engine, meetingCoupler);

        buildUi();
        rebuildAllTunerPanels();
        refreshProvenanceReport();
        simulator.stepAndPublish(0.016f);

        lastTickNanos = System.nanoTime();
        Timer timer = new Timer(16, e -> onUiTick());
        timer.start();

        setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
        addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosing(WindowEvent e) {
                timer.stop();
                soundOutput.close();
                System.exit(0);
            }
        });
        setMinimumSize(new Dimension(1120, 720));
        setSize(1400, 860);
        setLocationRelativeTo(null);
    }

    private void buildUi() {
        getContentPane().setBackground(BG_DARK);
        setLayout(new BorderLayout(8, 8));

        // === 顶部工具栏 ===
        JPanel topBar = new JPanel(new BorderLayout(8, 4));
        topBar.setBackground(BG_PANEL);
        topBar.setBorder(BorderFactory.createEmptyBorder(8, 10, 8, 10));

        JPanel controlsLeft = new JPanel(new FlowLayout(FlowLayout.LEFT, 6, 2));
        controlsLeft.setOpaque(false);

        playStopBtn = makeButton("启动音频", new Color(36, 130, 82));
        playStopBtn.addActionListener(e -> toggleAudio());
        controlsLeft.add(playStopBtn);

        controlsLeft.add(makeMutedLabel("模式:"));
        outputModeBox = makeEnumCombo(OutputMode.values(), PrismriverStudioApp::formatOutputMode);
        outputModeBox.setSelectedItem(engine.getOutputMode());
        outputModeBox.addActionListener(e -> engine.setOutputMode((OutputMode) outputModeBox.getSelectedItem()));
        controlsLeft.add(outputModeBox);

        controlsLeft.add(makeMutedLabel("听音:"));
        listenerTypeBox = makeEnumCombo(ListenerType.values(), PrismriverStudioApp::formatListenerType);
        listenerTypeBox.setSelectedItem(simulator.listenerType);
        listenerTypeBox.addActionListener(e -> {
            if (!updatingUiFromSim) {
                simulator.listenerType = (ListenerType) listenerTypeBox.getSelectedItem();
            }
        });
        controlsLeft.add(listenerTypeBox);

        controlsLeft.add(makeMutedLabel("环境:"));
        envTypeBox = makeEnumCombo(EnvironmentType.values(), PrismriverStudioApp::formatEnvironmentType);
        envTypeBox.setSelectedItem(simulator.environmentType);
        envTypeBox.addActionListener(e -> {
            if (!updatingUiFromSim) {
                simulator.environmentType = (EnvironmentType) envTypeBox.getSelectedItem();
            }
        });
        controlsLeft.add(envTypeBox);

        controlsLeft.add(makeMutedLabel("多普勒:"));
        dopplerModeBox = makeEnumCombo(DopplerMode.values(), PrismriverStudioApp::formatDopplerMode);
        dopplerModeBox.setSelectedItem(engine.getDopplerMode());
        dopplerModeBox.addActionListener(e -> engine.setDopplerMode((DopplerMode) dopplerModeBox.getSelectedItem()));
        controlsLeft.add(dopplerModeBox);

        JPanel controlsRight = new JPanel(new FlowLayout(FlowLayout.RIGHT, 6, 2));
        controlsRight.setOpaque(false);

        JButton loadJsonBtn = makeButton("加载JSON", BG_CARD);
        loadJsonBtn.addActionListener(e -> onLoadJson());
        JButton saveJsonBtn = makeButton("保存JSON", BG_CARD);
        saveJsonBtn.addActionListener(e -> onSaveJson());
        JButton exportWavBtn = makeButton("导出WAV", new Color(46, 98, 156));
        exportWavBtn.setToolTipText("导出 48 kHz 立体声 WAV（通过、站台进出站场景自动导出全程）");
        exportWavBtn.addActionListener(e -> onExportWav());
        controlsRight.add(loadJsonBtn);
        controlsRight.add(saveJsonBtn);
        controlsRight.add(exportWavBtn);

        provenanceBanner = new JLabel();
        provenanceBanner.setFont(uiFont(Font.BOLD, 12));
        provenanceBanner.setForeground(ACCENT_AMBER);
        provenanceBanner.setBorder(BorderFactory.createEmptyBorder(2, 4, 0, 4));
        updateProvenanceBanner();

        topBar.add(controlsLeft, BorderLayout.WEST);
        topBar.add(controlsRight, BorderLayout.EAST);
        topBar.add(provenanceBanner, BorderLayout.SOUTH);
        add(topBar, BorderLayout.NORTH);

        // === 左侧面板：牵引编组控制台 + 环境事件触发 + 7总线混音台 ===
        JPanel leftCol = new JPanel();
        leftCol.setLayout(new BoxLayout(leftCol, BoxLayout.Y_AXIS));
        leftCol.setBackground(BG_DARK);
        leftCol.setBorder(BorderFactory.createEmptyBorder(0, 8, 6, 4));

        leftCol.add(buildTractionCard());
        leftCol.add(Box.createVerticalStrut(6));
        leftCol.add(buildEventsCard());
        leftCol.add(Box.createVerticalStrut(6));
        leftCol.add(buildMixerCard());

        ScrollableColumnPanel leftWrap = new ScrollableColumnPanel();
        leftWrap.setLayout(new BorderLayout());
        leftWrap.setBackground(BG_DARK);
        leftWrap.add(leftCol, BorderLayout.NORTH);

        JScrollPane leftScroll = new JScrollPane(leftWrap,
                ScrollPaneConstants.VERTICAL_SCROLLBAR_AS_NEEDED,
                ScrollPaneConstants.HORIZONTAL_SCROLLBAR_NEVER);
        leftScroll.setBorder(null);
        leftScroll.setPreferredSize(new Dimension(370, 500));
        leftScroll.setMinimumSize(new Dimension(340, 260));
        leftScroll.getViewport().setBackground(BG_DARK);
        leftScroll.getVerticalScrollBar().setUnitIncrement(16);

        // 左下角常驻系统资源与实时音频负荷可视化面板
        JPanel monitorWrap = new JPanel(new BorderLayout());
        monitorWrap.setBackground(BG_DARK);
        monitorWrap.setBorder(BorderFactory.createEmptyBorder(0, 8, 2, 4));
        monitorWrap.add(systemMonitorPanel, BorderLayout.CENTER);

        JPanel leftDock = new JPanel(new BorderLayout(0, 6));
        leftDock.setBackground(BG_DARK);
        leftDock.setPreferredSize(new Dimension(370, 680));
        leftDock.add(leftScroll, BorderLayout.CENTER);
        leftDock.add(monitorWrap, BorderLayout.SOUTH);
        add(leftDock, BorderLayout.WEST);

        // === 中间面板：轨道俯视图 / 站台测试专场 + FFT 实时频谱 / 瀑布语谱图 ===
        JPanel centerCol = new JPanel(new BorderLayout(0, 8));
        centerCol.setBackground(BG_DARK);
        trackPanel.setBorder(BorderFactory.createLineBorder(new Color(45, 55, 70)));
        spectrumPanel.setBorder(BorderFactory.createLineBorder(new Color(45, 55, 70)));

        centerTopTabs = new JTabbedPane();
        centerTopTabs.setBackground(BG_PANEL);
        centerTopTabs.setForeground(FG_TEXT);
        centerTopTabs.setFont(uiFont(Font.BOLD, 12));
        centerTopTabs.addTab("轨道俯视图", trackPanel);
        centerTopTabs.addTab("站台测试专场 (车外静止)", platformTestPanel);
        centerTopTabs.addTab("两车交会专场 (车内听音)", meetingPanel);
        centerTopTabs.addChangeListener(e -> {
            Component sel = centerTopTabs.getSelectedComponent();
            if (sel == meetingPanel) {
                meetingPanel.activateMeetingMode();
            } else {
                meetingPanel.deactivateMeetingMode();
                if (sel == platformTestPanel) {
                    platformTestPanel.activatePlatformMode();
                }
            }
        });
        centerTopTabs.setPreferredSize(new Dimension(640, 316));

        centerCol.add(centerTopTabs, BorderLayout.NORTH);
        centerCol.add(spectrumPanel, BorderLayout.CENTER);
        add(centerCol, BorderLayout.CENTER);

        // === 右侧面板：5 个实时调参 & 数据溯源标签页 ===
        JTabbedPane rightTabs = new JTabbedPane();
        rightTabs.setPreferredSize(new Dimension(355, 680));
        rightTabs.setBackground(BG_PANEL);
        rightTabs.setForeground(FG_TEXT);
        rightTabs.setFont(uiFont(Font.BOLD, 12));

        setupVerticalTuner(eqReverbTunerPanel);
        setupVerticalTuner(pwmTunerPanel);
        setupVerticalTuner(aeroAmbTunerPanel);
        setupVerticalTuner(mechEventsTunerPanel);

        rightTabs.addTab("滤波/混响", wrapScroll(eqReverbTunerPanel));
        rightTabs.addTab("PWM/共振", wrapScroll(pwmTunerPanel));
        rightTabs.addTab("气动/环境", wrapScroll(aeroAmbTunerPanel));
        rightTabs.addTab("机械/轮轨", wrapScroll(mechEventsTunerPanel));

        provenanceArea.setEditable(false);
        provenanceArea.setBackground(new Color(18, 22, 29));
        provenanceArea.setForeground(new Color(205, 220, 236));
        provenanceArea.setFont(uiFont(Font.PLAIN, 12));
        provenanceArea.setLineWrap(true);
        provenanceArea.setWrapStyleWord(true);
        JScrollPane provScroll = new JScrollPane(provenanceArea);
        provScroll.setBorder(null);
        rightTabs.addTab("数据溯源", provScroll);

        JPanel rightWrap = new JPanel(new BorderLayout());
        rightWrap.setBackground(BG_DARK);
        rightWrap.setBorder(BorderFactory.createEmptyBorder(0, 0, 0, 8));
        rightWrap.add(rightTabs, BorderLayout.CENTER);
        add(rightWrap, BorderLayout.EAST);

        // === 底部状态栏 ===
        JPanel bottomBar = new JPanel(new BorderLayout());
        bottomBar.setBackground(BG_PANEL);
        bottomBar.setBorder(BorderFactory.createEmptyBorder(5, 10, 5, 10));
        statusLabel = new JLabel("就绪。点击左上角「启动音频」开始实时试听与分析。");
        statusLabel.setForeground(FG_TEXT);
        statusLabel.setFont(uiFont(Font.PLAIN, 12));
        bottomBar.add(statusLabel, BorderLayout.WEST);
        add(bottomBar, BorderLayout.SOUTH);
    }

    private void setupVerticalTuner(JPanel panel) {
        panel.setLayout(new BoxLayout(panel, BoxLayout.Y_AXIS));
        panel.setBackground(BG_PANEL);
        panel.setBorder(BorderFactory.createEmptyBorder(8, 8, 8, 8));
    }

    private JScrollPane wrapScroll(JPanel panel) {
        JScrollPane sp = new JScrollPane(panel,
                ScrollPaneConstants.VERTICAL_SCROLLBAR_AS_NEEDED,
                ScrollPaneConstants.HORIZONTAL_SCROLLBAR_NEVER);
        sp.setBorder(null);
        sp.getViewport().setBackground(BG_PANEL);
        sp.getVerticalScrollBar().setUnitIncrement(16);
        return sp;
    }

    private JPanel buildTractionCard() {
        JPanel p = new JPanel(new GridBagLayout());
        p.setBackground(BG_PANEL);
        p.setBorder(makeTitledBorder("牵引与编组控制台"));
        p.setAlignmentX(Component.LEFT_ALIGNMENT);
        GridBagConstraints gc = new GridBagConstraints();
        gc.insets = new Insets(3, 5, 3, 5);
        gc.fill = GridBagConstraints.HORIZONTAL;
        gc.weightx = 0.5;

        int row = 0;
        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        formationBox = makeEnumCombo(builtins, model -> model.displayName == null ? model.id : model.displayName);
        formationBox.addActionListener(e -> {
            VehiclePreset selected = (VehiclePreset) formationBox.getSelectedItem();
            if (selected == null || selected == engine.getPreset()) return;
            engine.setPreset(selected);
            oncomingEngine.setPreset(selected);
            meetingSimulator.rebuildOncomingFormation();
            simulator.listenerCarriageIndex = Math.min(simulator.listenerCarriageIndex, selected.defaultCars - 1);
            simulator.rebuildFormationIfNeeded();
            simulator.stepAndPublish(0);
            outputModeBox.setSelectedItem(selected.tuning.defaultMode);
            dopplerModeBox.setSelectedItem(selected.exterior.defaultDopplerMode);
            updateProvenanceBanner();
            rebuildAllTunerPanels();
            refreshProvenanceReport();
        });
        p.add(formationBox, gc);

        gc.gridy = row++;
        scenarioBox = new JComboBox<>(StudioSimulator.Scenario.values());
        scenarioBox.setFont(uiFont(Font.PLAIN, 12));
        scenarioBox.addActionListener(e -> {
            if (updatingUiFromSim) return;
            StudioSimulator.Scenario sc = (StudioSimulator.Scenario) scenarioBox.getSelectedItem();
            if (sc != null) {
                simulator.setScenario(sc);
                syncControlsFromSim();
            }
        });
        p.add(scenarioBox, gc);

        gc.gridy = row++;
        stageBadge = new JLabel("PWM 阶段: 封锁", JLabel.CENTER);
        stageBadge.setOpaque(true);
        stageBadge.setBackground(new Color(22, 46, 68));
        stageBadge.setForeground(ACCENT_CYAN);
        stageBadge.setFont(uiFont(Font.BOLD, 12));
        stageBadge.setBorder(BorderFactory.createEmptyBorder(4, 6, 4, 6));
        p.add(stageBadge, gc);

        gc.gridy = row++;
        gc.gridwidth = 1;
        gc.gridx = 0;
        p.add(makeMutedLabel("车外听音高度 (m)"), gc);
        gc.gridx = 1;
        heightSpinner = new JSpinner(new SpinnerNumberModel(1.7, 0.1, 30.0, 0.1));
        heightSpinner.addChangeListener(e -> {
            if (!updatingUiFromSim) simulator.listenerHeight = ((Number) heightSpinner.getValue()).floatValue();
        });
        p.add(heightSpinner, gc);

        // --- 手动速度控制（滑块 + 精确数字框 + 快捷车速按钮） ---
        gc.gridwidth = 1;
        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("运行速度 (km/h):"), gc);
        speedSpinner = new JSpinner(new SpinnerNumberModel(45.0, 0.0, 500.0, 5.0));
        speedSpinner.setFont(uiFont(Font.BOLD, 12));
        speedSpinner.addChangeListener(e -> {
            if (updatingUiFromSim) return;
            float v = ((Number) speedSpinner.getValue()).floatValue();
            applyManualSpeedFromUi(v, false);
        });
        gc.gridx = 1; p.add(speedSpinner, gc);
        row++;

        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        speedSlider = makeSlider(0, 5000, 450);
        speedSlider.addChangeListener(e -> {
            if (updatingUiFromSim) return;
            float v = speedSlider.getValue() * 0.1f;
            applyManualSpeedFromUi(v, true);
        });
        p.add(speedSlider, gc);

        // 快捷车速按钮行
        JPanel speedQuickRow = new JPanel(new GridLayout(1, 5, 3, 0));
        speedQuickRow.setOpaque(false);
        float[] quickSpeeds = {0.0f, 80.0f, 200.0f, 350.0f, 486.1f};
        String[] quickSpeedLabels = {"0", "80", "200", "350", "486"};
        for (int i = 0; i < quickSpeeds.length; i++) {
            final float targetSpd = quickSpeeds[i];
            JButton qb = makeMiniButton(quickSpeedLabels[i], BG_CARD);
            qb.setToolTipText(String.format("立即设定速度为 %.1f km/h", targetSpd));
            qb.addActionListener(e -> {
                simulator.manualAccelMps2 = 0.0f;
                applyManualSpeedFromUi(targetSpd, false);
                syncControlsFromSim();
            });
            speedQuickRow.add(qb);
        }
        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        p.add(speedQuickRow, gc);

        // --- 手动加速度控制（滑块 + 实时读数 + 级位按钮 + 加速目标上限） ---
        gc.gridwidth = 1;
        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("手动加速度:"), gc);
        accelReadout = makeValueLabel("0.00 m/s² (定速)");
        gc.gridx = 1; p.add(accelReadout, gc);
        row++;

        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        accelSlider = makeSlider(-200, 200, 0);
        accelSlider.addChangeListener(e -> {
            if (updatingUiFromSim) return;
            float a = accelSlider.getValue() * 0.01f;
            applyManualAccelFromUi(a);
        });
        p.add(accelSlider, gc);

        JPanel accelQuickRow = new JPanel(new GridLayout(1, 5, 3, 0));
        accelQuickRow.setOpaque(false);
        float[] quickAccels = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
        String[] quickAccelLabels = {"制-1.0", "减-0.5", "定速0", "加+0.5", "全+1.0"};
        Color[] quickAccelColors = {
                new Color(145, 52, 52), new Color(115, 68, 48), BG_CARD,
                new Color(44, 102, 82), new Color(36, 128, 86)
        };
        for (int i = 0; i < quickAccels.length; i++) {
            final float targetA = quickAccels[i];
            JButton ab = makeMiniButton(quickAccelLabels[i], quickAccelColors[i]);
            ab.setToolTipText(String.format("设定手动加速度 %.2f m/s² (%.1f km/h/s)", targetA, targetA * 3.6f));
            ab.addActionListener(e -> {
                applyManualAccelFromUi(targetA);
                syncControlsFromSim();
            });
            accelQuickRow.add(ab);
        }
        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        p.add(accelQuickRow, gc);

        gc.gridwidth = 1;
        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("加速目标限速 (km/h):"), gc);
        speedLimitSpinner = new JSpinner(new SpinnerNumberModel(486.1, 10.0, 500.0, 10.0));
        speedLimitSpinner.setFont(uiFont(Font.PLAIN, 12));
        speedLimitSpinner.addChangeListener(e -> {
            simulator.manualSpeedLimitKmh = ((Number) speedLimitSpinner.getValue()).floatValue();
        });
        gc.gridx = 1; p.add(speedLimitSpinner, gc);
        row++;

        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        JCheckBox coupleTractionChk = makeCheckBox("加速度自动联动牵引/再生制动工况", simulator.autoCoupleTraction);
        coupleTractionChk.addActionListener(e -> simulator.autoCoupleTraction = coupleTractionChk.isSelected());
        p.add(coupleTractionChk, gc);

        gc.gridwidth = 1;
        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("牵引工况:"), gc);
        tractionModeBox = makeEnumCombo(TractionMode.values(), PrismriverStudioApp::formatTractionMode);
        tractionModeBox.setSelectedItem(simulator.tractionMode);
        tractionModeBox.addActionListener(e -> {
            if (!updatingUiFromSim) {
                simulator.tractionMode = (TractionMode) tractionModeBox.getSelectedItem();
            }
        });
        gc.gridx = 1; p.add(tractionModeBox, gc);
        row++;

        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("转矩负载:"), gc);
        torqueReadout = makeValueLabel("72%");
        gc.gridx = 1; p.add(torqueReadout, gc);
        row++;

        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        torqueSlider = makeSlider(-100, 100, 72);
        torqueSlider.addChangeListener(e -> {
            if (!updatingUiFromSim) {
                simulator.torqueNormalized = torqueSlider.getValue() * 0.01f;
                torqueReadout.setText(torqueSlider.getValue() + "%");
            }
        });
        p.add(torqueSlider, gc);

        gc.gridwidth = 1;
        gc.gridy = row; gc.gridx = 0; p.add(makeMutedLabel("磁通强度:"), gc);
        gc.gridx = 1; p.add(makeMutedLabel("主输出音量:"), gc);
        row++;
        gc.gridx = 0; gc.gridy = row;
        fluxSlider = makeSlider(0, 100, 85);
        fluxSlider.addChangeListener(e -> {
            if (!updatingUiFromSim) simulator.fluxNormalized = fluxSlider.getValue() * 0.01f;
        });
        p.add(fluxSlider, gc);
        gc.gridx = 1;
        masterVolSlider = makeSlider(0, 150, 100);
        masterVolSlider.addChangeListener(e -> engine.setMasterGain(masterVolSlider.getValue() * 0.01f));
        p.add(masterVolSlider, gc);
        row++;

        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        mixedChk = makeCheckBox("混装转向架 (4-6号车换装替代 IGBT)", simulator.mixedBogiesEnabled);
        mixedChk.addActionListener(e -> simulator.setMixedBogiesEnabled(mixedChk.isSelected()));
        p.add(mixedChk, gc);

        gc.gridy = row++;
        slipChk = makeCheckBox("1单元空转打滑 (+18% 频率聚类分裂)", simulator.wheelSlipUnit1Enabled);
        slipChk.addActionListener(e -> simulator.wheelSlipUnit1Enabled = slipChk.isSelected());
        p.add(slipChk, gc);

        gc.gridy = row++;
        JCheckBox pantoChk = makeCheckBox("启用车顶受电弓气动与电弧声源", simulator.roofPantographsEnabled);
        pantoChk.addActionListener(e -> simulator.roofPantographsEnabled = pantoChk.isSelected());
        p.add(pantoChk, gc);

        gc.gridy = row++;
        JCheckBox decoupleChk = makeCheckBox("动态解编 5-6号车 (验证拓扑邻接更新)", simulator.decoupledAtMid);
        decoupleChk.addActionListener(e -> simulator.setDecoupledAtMid(decoupleChk.isSelected()));
        p.add(decoupleChk, gc);

        return p;
    }

    private JPanel buildEventsCard() {
        JPanel p = new JPanel(new GridBagLayout());
        p.setBackground(BG_PANEL);
        p.setBorder(makeTitledBorder("环境、气动与瞬态事件"));
        p.setAlignmentX(Component.LEFT_ALIGNMENT);
        GridBagConstraints gc = new GridBagConstraints();
        gc.insets = new Insets(3, 5, 3, 5);
        gc.fill = GridBagConstraints.HORIZONTAL;
        gc.weightx = 0.5;

        int row = 0;
        JLabel windLbl = makeMutedLabel("自然环境风速: 4.5 m/s");
        gc.gridx = 0; gc.gridy = row++; gc.gridwidth = 2;
        p.add(windLbl, gc);

        windSlider = makeSlider(0, 250, 45);
        windSlider.addChangeListener(e -> {
            simulator.ambientWindMps = windSlider.getValue() * 0.1f;
            windLbl.setText(String.format("自然环境风速: %.1f m/s", simulator.ambientWindMps));
        });
        gc.gridy = row++;
        p.add(windSlider, gc);

        JLabel flangeLbl = makeMutedLabel("曲线轮缘啸叫强度: 0%");
        gc.gridy = row++;
        p.add(flangeLbl, gc);

        JSlider flangeSlider = makeSlider(0, 100, 0);
        flangeSlider.addChangeListener(e -> {
            float v = flangeSlider.getValue() * 0.01f;
            engine.setCurveFlangeIntensity(v);
            flangeLbl.setText("曲线轮缘啸叫强度: " + flangeSlider.getValue() + "%");
        });
        gc.gridy = row++;
        p.add(flangeSlider, gc);

        gc.gridwidth = 1;
        JCheckBox compChk = makeCheckBox("空气压缩机", engine.isAirCompressorEnabled());
        compChk.addActionListener(e -> engine.setAirCompressorEnabled(compChk.isSelected()));
        gc.gridx = 0; gc.gridy = row; p.add(compChk, gc);

        JCheckBox blowerChk = makeCheckBox("牵引冷却风机", engine.isTractionBlowerEnabled());
        blowerChk.addActionListener(e -> engine.setTractionBlowerEnabled(blowerChk.isSelected()));
        gc.gridx = 1; gc.gridy = row++; p.add(blowerChk, gc);

        gc.gridwidth = 2; gc.gridx = 0; gc.gridy = row++;
        JCheckBox jointChk = makeCheckBox("演示：25 m 有缝轨道（按轮对位置触发）", simulator.virtualJointTrackEnabled);
        jointChk.addActionListener(e -> simulator.virtualJointTrackEnabled = jointChk.isSelected());
        p.add(jointChk, gc);
        gc.gridy = row++;
        JCheckBox frictionChk = makeCheckBox("手动摩擦制动（独立于牵引模式）", simulator.manualFrictionEnabled);
        frictionChk.addActionListener(e -> simulator.manualFrictionEnabled = frictionChk.isSelected());
        p.add(frictionChk, gc);
        JLabel forceLbl = makeMutedLabel("手动实际摩擦力：30 kN / 转向架");
        gc.gridy = row++; p.add(forceLbl, gc);
        JSlider forceSlider = makeSlider(0, 100, 30);
        forceSlider.addChangeListener(e -> { simulator.manualFrictionForceN = forceSlider.getValue() * 1000.0f;
            forceLbl.setText("手动实际摩擦力：" + forceSlider.getValue() + " kN / 转向架"); });
        gc.gridy = row++; p.add(forceSlider, gc);
        JLabel valveLbl = makeMutedLabel("手动阀门排气：0%");
        gc.gridy = row++; p.add(valveLbl, gc);
        JSlider valveSlider = makeSlider(0, 100, 0);
        valveSlider.addChangeListener(e -> { simulator.manualValveExhaust = valveSlider.getValue() * .01f;
            valveLbl.setText("手动阀门排气：" + valveSlider.getValue() + "%"); });
        gc.gridy = row++; p.add(valveSlider, gc);
        gc.gridwidth = 1;

        VehiclePreset impactPreset = engine.getPreset();
        if (impactPreset != null) {
            if (impactPreset.wheelRailImpact == null) {
                impactPreset.wheelRailImpact = new willow.train.prismriver.profile.WheelRailImpactProfile();
                MechanicalAcousticProfile legacy = impactPreset.getFallbackMechanical();
                if (legacy != null) impactPreset.wheelRailImpact.masterGain = legacy.switchImpactGain;
            }
            gc.gridwidth = 2; gc.gridx = 0; gc.gridy = row++;
            JLabel impactLbl = makeMutedLabel(String.format("撞轨声增益：%.0f%%", impactPreset.wheelRailImpact.masterGain * 100));
            p.add(impactLbl, gc);
            JSlider impactSlider = makeSlider(0, 300, Math.round(impactPreset.wheelRailImpact.masterGain * 100));
            impactSlider.addChangeListener(e -> {
                VehiclePreset current = engine.getPreset();
                if (current != null) {
                    if (current.wheelRailImpact == null) current.wheelRailImpact = new willow.train.prismriver.profile.WheelRailImpactProfile();
                    current.wheelRailImpact.masterGain = impactSlider.getValue() * .01f;
                }
                impactLbl.setText("撞轨声增益：" + impactSlider.getValue() + "%");
            });
            gc.gridy = row++; p.add(impactSlider, gc); gc.gridwidth = 1;
        }

        JButton switchBtn = makeButton("单次道岔演示冲击", BG_CARD);
        switchBtn.addActionListener(e -> engine.triggerSwitchImpact(1.0f));
        gc.gridx = 0; gc.gridy = row; p.add(switchBtn, gc);

        JButton arcBtn = makeButton("受电弓电弧", new Color(130, 88, 34));
        arcBtn.addActionListener(e -> engine.triggerPantographArc(1.0f));
        gc.gridx = 1; gc.gridy = row++; p.add(arcBtn, gc);

        JButton tunInBtn = makeButton("进入隧道", new Color(64, 78, 122));
        tunInBtn.addActionListener(e -> {
            simulator.environmentType = EnvironmentType.TUNNEL;
            envTypeBox.setSelectedItem(EnvironmentType.TUNNEL);
            engine.triggerTunnelPortal(true, simulator.speedKmh / 3.6f);
        });
        gc.gridx = 0; gc.gridy = row; p.add(tunInBtn, gc);

        JButton tunOutBtn = makeButton("驶出隧道", new Color(56, 98, 92));
        tunOutBtn.addActionListener(e -> {
            simulator.environmentType = EnvironmentType.VIADUCT;
            envTypeBox.setSelectedItem(EnvironmentType.VIADUCT);
            engine.triggerTunnelPortal(false, simulator.speedKmh / 3.6f);
        });
        gc.gridx = 1; gc.gridy = row++; p.add(tunOutBtn, gc);

        return p;
    }

    private JPanel buildMixerCard() {
        JPanel p = new JPanel(new GridLayout(SourceBus.COUNT, 1, 4, 4));
        p.setBackground(BG_PANEL);
        p.setBorder(makeTitledBorder("7总线混音台 (静音 / 独奏 / 峰值)"));
        p.setAlignmentX(Component.LEFT_ALIGNMENT);

        for (SourceBus bus : SourceBus.values()) {
            JPanel row = new JPanel(new BorderLayout(4, 0));
            row.setOpaque(false);

            JLabel lbl = new JLabel(shortBusName(bus));
            lbl.setForeground(FG_TEXT);
            lbl.setFont(uiFont(Font.PLAIN, 12));
            lbl.setPreferredSize(new Dimension(78, 20));
            row.add(lbl, BorderLayout.WEST);

            JProgressBar bar = new JProgressBar(0, 100);
            bar.setBackground(new Color(18, 22, 29));
            bar.setForeground(bus == SourceBus.AMBIENT ? ACCENT_CYAN : ACCENT_GREEN);
            bar.setBorderPainted(false);
            bar.setPreferredSize(new Dimension(80, 16));
            busMeters[bus.ordinal()] = bar;
            row.add(bar, BorderLayout.CENTER);

            JPanel btns = new JPanel(new FlowLayout(FlowLayout.RIGHT, 2, 0));
            btns.setOpaque(false);
            JCheckBox mChk = makeCheckBox("静", false);
            mChk.setToolTipText("静音该总线 (Mute)");
            mChk.addActionListener(e -> engine.setBusMuted(bus, mChk.isSelected()));
            JCheckBox sChk = makeCheckBox("独", false);
            sChk.setToolTipText("独奏该总线 (Solo)");
            sChk.addActionListener(e -> engine.setBusSolo(bus, sChk.isSelected()));
            btns.add(mChk);
            btns.add(sChk);
            row.add(btns, BorderLayout.EAST);

            p.add(row);
        }
        return p;
    }

    private void rebuildAllTunerPanels() {
        rebuildEqReverbPanel();
        rebuildPwmResPanel();
        rebuildAeroAmbPanel();
        rebuildMechEventsPanel();
        if (platformTestPanel != null) {
            platformTestPanel.rebuildExteriorTuners();
        }
    }

    private void rebuildEqReverbPanel() {
        eqReverbTunerPanel.removeAll();
        VehiclePreset preset = engine.getPreset();
        if (preset == null) return;

        // 1. 客室 VVVF 音量与隔声传递控制
        CarbodyAcousticProfile car = preset.getCarbody(preset.defaultCarbodyProfileRef);
        if (car == null) car = preset.getFallbackCarbody();
        if (car != null) {
            final CarbodyAcousticProfile c = car;
            addSectionHeader(eqReverbTunerPanel, "车底反射与客室隔声", ACCENT_AMBER);
            JPanel card = makeCard();
            addFloatSlider(card, "车外通风辐射", c.exteriorVentilationGain, 0.0f, .5f, 1000, v -> c.exteriorVentilationGain = v);
            addFloatSlider(card, "车底传动系早期反射比", c.underframeReflection, 0.0f, 1.0f, 100, v -> c.underframeReflection = v);
            addFloatSlider(card, "客室 VVVF 音量系数", c.cabinVvvfGain, 0.0f, 1.5f, 100, v -> c.cabinVvvfGain = v);
            addFloatSlider(card, "结构传声增益", c.structureBorneGain, 0.0f, 1.2f, 100, v -> c.structureBorneGain = v);
            addFloatSlider(card, "车底空气传声增益", c.airborneGain, 0.0f, 1.0f, 100, v -> c.airborneGain = v);
            addFloatSlider(card, "相邻车厢传声增益", c.interCarGain, 0.0f, 1.0f, 100, v -> c.interCarGain = v);
            eqReverbTunerPanel.add(card);
            eqReverbTunerPanel.add(Box.createVerticalStrut(6));
        }

        // 2. 低 / 中 / 高三段可调滤波器 (3-Band EQ)
        final TuningProfile t = preset.tuning;
        addSectionHeader(eqReverbTunerPanel, "低 / 中 / 高 三段滤波器 (3-Band EQ)", ACCENT_CYAN);
        JPanel eqCard = makeCard();
        JCheckBox eqEnChk = makeCheckBox("启用低中高三段滤波器", t.userEqEnabled);
        eqEnChk.addActionListener(e -> t.userEqEnabled = eqEnChk.isSelected());
        eqCard.add(eqEnChk);

        addFloatSlider(eqCard, "低频增益 Low (dB)", t.lowEqGainDb, -18.0f, 12.0f, 10, v -> t.lowEqGainDb = v);
        addFloatSlider(eqCard, "低频频点 Low (Hz)", t.lowEqFreqHz, 60.0f, 500.0f, 1, v -> t.lowEqFreqHz = v);
        addFloatSlider(eqCard, "中频增益 Mid (dB)", t.midEqGainDb, -18.0f, 12.0f, 10, v -> t.midEqGainDb = v);
        addFloatSlider(eqCard, "中频中心 Mid (Hz)", t.midEqFreqHz, 300.0f, 3500.0f, 1, v -> t.midEqFreqHz = v);
        addFloatSlider(eqCard, "中频带宽 Q 值", t.midEqQ, 0.4f, 4.0f, 10, v -> t.midEqQ = v);
        addFloatSlider(eqCard, "高频增益 High (dB)", t.highEqGainDb, -18.0f, 12.0f, 10, v -> t.highEqGainDb = v);
        addFloatSlider(eqCard, "高频频点 High (Hz)", t.highEqFreqHz, 1500.0f, 10000.0f, 1, v -> t.highEqFreqHz = v);

        JButton resetEqBtn = makeMiniButton("重置三段滤波器 (0 dB)", BG_PANEL);
        resetEqBtn.addActionListener(e -> {
            t.lowEqGainDb = 0.0f;
            t.midEqGainDb = 0.0f;
            t.highEqGainDb = 0.0f;
            t.lowEqFreqHz = 220.0f;
            t.midEqFreqHz = 1000.0f;
            t.midEqQ = 0.9f;
            t.highEqFreqHz = 4000.0f;
            rebuildEqReverbPanel();
        });
        eqCard.add(resetEqBtn);
        eqReverbTunerPanel.add(eqCard);
        eqReverbTunerPanel.add(Box.createVerticalStrut(6));

        // 3. 可调节立体声混响器 (Reverb)
        addSectionHeader(eqReverbTunerPanel, "立体声可调节混响器 (Reverb)", ACCENT_GREEN);
        JPanel revCard = makeCard();
        JCheckBox revEnChk = makeCheckBox("启用立体声混响器", t.reverbEnabled);
        revEnChk.addActionListener(e -> t.reverbEnabled = revEnChk.isSelected());
        revCard.add(revEnChk);

        addFloatSlider(revCard, "混响湿声比例 Wet", t.reverbWet, 0.0f, 0.85f, 100, v -> t.reverbWet = v);
        addFloatSlider(revCard, "空间大小 / 时长 Room", t.reverbRoomSize, 0.10f, 0.96f, 100, v -> t.reverbRoomSize = v);
        addFloatSlider(revCard, "高频阻尼吸收 Damp", t.reverbDamping, 0.05f, 0.95f, 100, v -> t.reverbDamping = v);
        addFloatSlider(revCard, "立体声宽度 Width", t.reverbWidth, 0.0f, 1.0f, 100, v -> t.reverbWidth = v);

        JPanel revPresets = new JPanel(new GridLayout(1, 4, 3, 0));
        revPresets.setOpaque(false);
        JButton rpDry = makeMiniButton("干声", BG_PANEL);
        rpDry.addActionListener(e -> { t.reverbEnabled = false; t.reverbWet = 0.0f; rebuildEqReverbPanel(); });
        JButton rpCabin = makeMiniButton("客室", BG_PANEL);
        rpCabin.addActionListener(e -> { t.reverbEnabled = true; t.reverbWet = 0.55f; t.reverbRoomSize = 0.70f; t.reverbDamping = 0.80f; t.reverbWidth = 0.98f; rebuildEqReverbPanel(); });
        JButton rpStation = makeMiniButton("站台", BG_PANEL);
        rpStation.addActionListener(e -> { t.reverbEnabled = true; t.reverbWet = 0.36f; t.reverbRoomSize = 0.72f; t.reverbDamping = 0.42f; t.reverbWidth = 0.92f; rebuildEqReverbPanel(); });
        JButton rpTunnel = makeMiniButton("隧道", BG_PANEL);
        rpTunnel.addActionListener(e -> { t.reverbEnabled = true; t.reverbWet = 0.52f; t.reverbRoomSize = 0.88f; t.reverbDamping = 0.30f; t.reverbWidth = 0.95f; rebuildEqReverbPanel(); });
        revPresets.add(rpDry);
        revPresets.add(rpCabin);
        revPresets.add(rpStation);
        revPresets.add(rpTunnel);
        revCard.add(revPresets);

        eqReverbTunerPanel.add(revCard);
        eqReverbTunerPanel.revalidate();
        eqReverbTunerPanel.repaint();
    }

    private void rebuildPwmResPanel() {
        pwmTunerPanel.removeAll();
        VehiclePreset preset = engine.getPreset();
        if (preset == null || preset.motors.isEmpty()) return;

        MotorAcousticProfile mp = preset.motors.values().iterator().next();
        addSectionHeader(pwmTunerPanel, "牵引电机: " + mp.profileId + " [" + formatProvenance(mp.provenance) + "]", ACCENT_CYAN);

        for (ModulationStageProfile st : mp.modulationStages) {
            JPanel card = makeCard();
            String desc = st.mode == ModulationMode.ASYNCHRONOUS
                    ? String.format("%s (异步 %.0f Hz)", st.id, st.annotatedCarrierHz)
                    : String.format("%s (同步 %d脉冲)", st.id, st.annotatedPulseRatio);
            card.add(makeBoldLabel(desc));

            if (st.mode == ModulationMode.ASYNCHRONOUS) {
                String caption = st.carrierRamp == null ? "载波频率 %.0f Hz" : "起始载波 %.0f Hz";
                if (st.carrierRamp != null) {
                    var ramp = st.carrierRamp;
                    card.add(makeMutedLabel(String.format("定子 %.0f–%.0f Hz · 过渡至 %.0f Hz",
                            ramp.startStatorHz(), ramp.endStatorHz(), ramp.endCarrierHz())));
                }
                JLabel cLbl = makeMutedLabel(String.format(caption, st.annotatedCarrierHz));
                JSlider cSlider = makeSlider(200, 2200, Math.round(st.annotatedCarrierHz));
                cSlider.addChangeListener(e -> {
                    st.annotatedCarrierHz = cSlider.getValue();
                    cLbl.setText(String.format(caption, st.annotatedCarrierHz));
                });
                card.add(cLbl);
                card.add(cSlider);
            }
            if (st.enterFreqHz > 0.0f) {
                JLabel eLbl = makeMutedLabel(String.format("切入 / 切出基频: %.0f / %.0f Hz", st.enterFreqHz, st.exitFreqHz));
                JSlider eSlider = makeSlider(10, 220, Math.round(st.enterFreqHz));
                eSlider.addChangeListener(e -> {
                    st.enterFreqHz = eSlider.getValue();
                    st.exitFreqHz = Math.max(5.0f, st.enterFreqHz - 4.0f);
                    eLbl.setText(String.format("切入 / 切出基频: %.0f / %.0f Hz", st.enterFreqHz, st.exitFreqHz));
                });
                card.add(eLbl);
                card.add(eSlider);
            }
            pwmTunerPanel.add(card);
            pwmTunerPanel.add(Box.createVerticalStrut(5));
        }

        pwmTunerPanel.add(new JSeparator());
        addSectionHeader(pwmTunerPanel, "结构共振峰 (连续状态 Biquad):", ACCENT_GREEN);

        for (int i = 0; i < mp.resonancePeaks.size(); i++) {
            ResonancePeakProfile rp = mp.resonancePeaks.get(i);
            JPanel card = makeCard();
            final int idx = i;
            JLabel fLbl = makeMutedLabel(String.format("共振峰 %d: %.0f Hz | Q=%.1f | %.1f dB",
                    i + 1, rp.centerFreqHz, rp.q, rp.gainDb));
            JSlider fSlider = makeSlider(150, 4000, Math.round(rp.centerFreqHz));
            JSlider gSlider = makeSlider(-60, 120, Math.round(rp.gainDb * 10));
            fSlider.addChangeListener(e -> {
                rp.centerFreqHz = fSlider.getValue();
                fLbl.setText(String.format("共振峰 %d: %.0f Hz | Q=%.1f | %.1f dB", idx + 1, rp.centerFreqHz, rp.q, rp.gainDb));
            });
            gSlider.addChangeListener(e -> {
                rp.gainDb = gSlider.getValue() * 0.1f;
                fLbl.setText(String.format("共振峰 %d: %.0f Hz | Q=%.1f | %.1f dB", idx + 1, rp.centerFreqHz, rp.q, rp.gainDb));
            });
            card.add(fLbl);
            card.add(fSlider);
            card.add(gSlider);
            pwmTunerPanel.add(card);
            pwmTunerPanel.add(Box.createVerticalStrut(5));
        }
        pwmTunerPanel.revalidate();
        pwmTunerPanel.repaint();
    }

    private void rebuildAeroAmbPanel() {
        aeroAmbTunerPanel.removeAll();
        VehiclePreset p = engine.getPreset();
        if (p == null) return;

        var body = p.getCarbody(p.defaultCarbodyProfileRef);
        var bogie = p.getBogie(p.defaultPoweredBogieProfileRef);
        AerodynamicAcousticProfile bodyAero = body == null ? null : p.getAero(body.carbodyAeroProfileRef);
        if (bodyAero == null && !p.aerodynamics.isEmpty()) bodyAero = p.aerodynamics.values().iterator().next();
        if (bodyAero != null) {
            addSectionHeader(aeroAmbTunerPanel, "车体参数化气动 (" + bodyAero.profileId + ")", ACCENT_CYAN);
            JPanel card = makeCard();
            final AerodynamicAcousticProfile a = bodyAero;
            addFloatSlider(card, "气动强度系数 K", a.noiseCoefficient, 0.0f, 1.2f, 100, v -> a.noiseCoefficient = v);
            addFloatSlider(card, "低频段增益", a.lowBandGain, 0.0f, 1.5f, 100, v -> a.lowBandGain = v);
            addFloatSlider(card, "中频段增益", a.midBandGain, 0.0f, 1.5f, 100, v -> a.midBandGain = v);
            addFloatSlider(card, "高频段增益", a.highBandGain, 0.0f, 1.5f, 100, v -> a.highBandGain = v);
            addFloatSlider(card, "头尾气动压力波", a.bowTailPressureWaveGain, 0.0f, 1.5f, 100, v -> a.bowTailPressureWaveGain = v);
            aeroAmbTunerPanel.add(card);
            aeroAmbTunerPanel.add(Box.createVerticalStrut(6));
        }

        AerodynamicAcousticProfile bogieAero = bogie == null ? null : p.getAero(bogie.aeroProfileRef);
        if (bogieAero != null) {
            addSectionHeader(aeroAmbTunerPanel, "转向架舱气动 (" + bogieAero.profileId + ")", ACCENT_CYAN);
            JPanel card = makeCard();
            addFloatSlider(card, "转向架气动系数", bogieAero.noiseCoefficient, 0.0f, 1.0f, 100, v -> bogieAero.noiseCoefficient = v);
            aeroAmbTunerPanel.add(card);
            aeroAmbTunerPanel.add(Box.createVerticalStrut(6));
        }

        AerodynamicAcousticProfile roofAero = body == null ? null : p.getAero(body.roofEquipmentAeroProfileRef);
        if (roofAero != null) {
            addSectionHeader(aeroAmbTunerPanel, "车顶受电弓气动 (" + roofAero.profileId + ")", ACCENT_AMBER);
            JPanel card = makeCard();
            addFloatSlider(card, "车外受电弓增益", p.exterior.exteriorPantographGain, 0, 1, 100,
                    v -> p.exterior.exteriorPantographGain = v);
            addFloatSlider(card, "受电弓涡流啸声", roofAero.vortexGain, 0, 1, 100,
                    v -> roofAero.vortexGain = v);
            addFloatSlider(card, "受电弓气动系数", roofAero.noiseCoefficient, 0.0f, 1.0f, 100, v -> roofAero.noiseCoefficient = v);
            addFloatSlider(card, "涡脱斯特劳哈尔系数", roofAero.vortexStrouhalFactor, 0.0f, 12.0f, 10, v -> roofAero.vortexStrouhalFactor = v);
            aeroAmbTunerPanel.add(card);
            aeroAmbTunerPanel.add(Box.createVerticalStrut(6));
        }

        AmbientAcousticProfile amb = p.ambient;
        if (amb != null) {
            addSectionHeader(aeroAmbTunerPanel, "环境声景与隧道声学", ACCENT_GREEN);
            JPanel card = makeCard();
            addFloatSlider(card, "车间连接处气流", p.exterior.exteriorGapGain, 0, 1, 1000,
                    v -> p.exterior.exteriorGapGain = v);
            addFloatSlider(card, "地面反射系数", p.exterior.groundReflectionGain, 0, 1, 100,
                    v -> p.exterior.groundReflectionGain = v);
            addFloatSlider(card, "自然风声增益", amb.naturalWindGain, 0.0f, 1.0f, 100, v -> amb.naturalWindGain = v);
            addFloatSlider(card, "高架箱梁低频共鸣", amb.viaductRumbleGain, 0.0f, 1.2f, 100, v -> amb.viaductRumbleGain = v);
            addFloatSlider(card, "声屏障反射混响", amb.noiseBarrierReflectionGain, 0.0f, 1.2f, 100, v -> amb.noiseBarrierReflectionGain = v);
            addFloatSlider(card, "隧道封闭轰鸣", amb.tunnelEnclosedRoarGain, 0.0f, 1.5f, 100, v -> amb.tunnelEnclosedRoarGain = v);
            addFloatSlider(card, "洞口压力波冲击", amb.tunnelPortalBoomGain, 0.0f, 1.5f, 100, v -> amb.tunnelPortalBoomGain = v);
            addFloatSlider(card, "客室耳压阻尼深度", amb.tunnelEarPressureDepth, 0.0f, 0.95f, 100, v -> amb.tunnelEarPressureDepth = v);
            addFloatSlider(card, "耳压恢复时长 (秒)", amb.tunnelEarPressureRecoverySec, 0.25f, 2.5f, 100, v -> amb.tunnelEarPressureRecoverySec = v);
            addFloatSlider(card, "受电弓电弧强度", amb.pantographArcGain, 0.0f, 1.5f, 100, v -> amb.pantographArcGain = v);
            aeroAmbTunerPanel.add(card);
        }
        aeroAmbTunerPanel.revalidate();
        aeroAmbTunerPanel.repaint();
    }

    private void rebuildMechEventsPanel() {
        mechEventsTunerPanel.removeAll();
        VehiclePreset p = engine.getPreset();
        if (p == null) return;

        if (!p.gearboxes.isEmpty()) {
            GearboxAcousticProfile g = p.gearboxes.values().iterator().next();
            addSectionHeader(mechEventsTunerPanel, "牵引齿轮箱 (" + g.profileId + ")", ACCENT_GREEN);
            JPanel card = makeCard();
            addFloatSlider(card, "齿轮箱总增益", g.masterGain, 0.0f, 1.0f, 100, v -> g.masterGain = v);
            addFloatSlider(card, "箱体共振频率 (Hz)", g.housingResonanceHz, 500.0f, 3500.0f, 1, v -> g.housingResonanceHz = v);
            addFloatSlider(card, "箱体共振增益 (dB)", g.housingResonanceDb, 0.0f, 12.0f, 10, v -> g.housingResonanceDb = v);
            mechEventsTunerPanel.add(card);
            mechEventsTunerPanel.add(Box.createVerticalStrut(6));
        }

        if (!p.mechanicals.isEmpty()) {
            MechanicalAcousticProfile m = p.mechanicals.values().iterator().next();
            addSectionHeader(mechEventsTunerPanel, "机械振动、悬挂与空压机", ACCENT_CYAN);
            JPanel card = makeCard();
            addFloatSlider(card, "空气弹簧悬挂低鸣", m.suspensionRumbleGain, 0.0f, 1.0f, 100, v -> m.suspensionRumbleGain = v);
            addFloatSlider(card, "牵引冷却风机增益", m.coolingBlowerGain, 0.0f, 0.5f, 100, v -> m.coolingBlowerGain = v);
            addFloatSlider(card, "过道岔冲击增益", m.switchImpactGain, 0.0f, 1.5f, 100, v -> m.switchImpactGain = v);
            addFloatSlider(card, "空压机运行增益", m.airCompressorGain, 0.0f, 1.0f, 100, v -> m.airCompressorGain = v);
            addFloatSlider(card, "空压机卸荷排气", m.compressorExhaustGain, 0.0f, 1.2f, 100, v -> m.compressorExhaustGain = v);
            addFloatSlider(card, "机械声总增益", m.masterGain, 0.0f, 1.0f, 100, v -> m.masterGain = v);
            mechEventsTunerPanel.add(card);
            mechEventsTunerPanel.add(Box.createVerticalStrut(6));
        }

        if (!p.wheelRails.isEmpty()) {
            WheelRailAcousticProfile w = p.wheelRails.values().iterator().next();
            addSectionHeader(mechEventsTunerPanel, "轮轨滚动与曲线轮缘啸叫", ACCENT_AMBER);
            JPanel card = makeCard();
            addFloatSlider(card, "轨道等效粗糙度", w.roughnessLevel, 0.0f, 1.5f, 100, v -> w.roughnessLevel = v);
            addFloatSlider(card, "钢轨振动衰减 (dB/m)", w.railDecayDbPerMeter, .2f, 3f, 100, v -> w.railDecayDbPerMeter = v);
            addFloatSlider(card, "轮缘啸叫增益", w.flangeSquealGain, 0.0f, 1.0f, 100, v -> w.flangeSquealGain = v);
            addFloatSlider(card, "啸叫主模态 (Hz)", w.flangeSquealFreq1Hz, 1500.0f, 4500.0f, 1, v -> w.flangeSquealFreq1Hz = v);
            addFloatSlider(card, "钢轨接头冲击强度", w.railJointStrength, 0.0f, 0.8f, 100, v -> w.railJointStrength = v);
            mechEventsTunerPanel.add(card);
        }
        mechEventsTunerPanel.revalidate();
        mechEventsTunerPanel.repaint();
    }

    private interface FloatSetter { void set(float v); }

    private void addFloatSlider(JPanel card, String name, float initVal, float min, float max, int scale, FloatSetter setter) {
        String format = scale == 1 ? "%s: %.0f" : scale == 10 ? "%s: %.1f" : scale == 1000 ? "%s: %.3f" : "%s: %.2f";
        JLabel lbl = makeMutedLabel(String.format(format, name, initVal));
        JSlider sl = makeSlider(Math.round(min * scale), Math.round(max * scale),
                Math.max(Math.round(min * scale), Math.min(Math.round(max * scale), Math.round(initVal * scale))));
        sl.addChangeListener(e -> {
            float val = sl.getValue() / (float) scale;
            setter.set(val);
            lbl.setText(String.format(format, name, val));
        });
        card.add(lbl);
        card.add(sl);
    }

    private void refreshProvenanceReport() {
        VehiclePreset p = engine.getPreset();
        if (p == null) return;
        StringBuilder sb = new StringBuilder();
        sb.append("=== 参数可信度与数据溯源审计 ===\n");
        sb.append("预设标识    : ").append(p.id).append('\n');
        sb.append("参考基线    : ").append(p.referenceProfileId).append('\n');
        sb.append("目标车型    : ").append(p.targetVehicle).append('\n');
        sb.append("迁移验证状态: ").append(formatTransferability(p.transferability)).append('\n');
        sb.append("总体可信度  : ").append(formatProvenance(p.provenance)).append('\n');
        sb.append("编组核验状态: ").append(p.formationValidationStatus).append('\n');
        sb.append("\n说明:\n").append(p.notes).append("\n\n");

        sb.append("--- 牵引电机 (Motors) ---\n");
        p.motors.values().forEach(m -> {
            sb.append(String.format("• %s [%s]\n  %s\n", m.profileId, formatProvenance(m.provenance), m.provenanceNote));
            for (ModulationStageProfile st : m.modulationStages) {
                sb.append(String.format("  - 阶段 %-10s [%s] %s\n", st.id, formatProvenance(st.provenance), st.provenanceNote));
            }
        });
        sb.append("\n--- 齿轮箱 (Gearboxes) ---\n");
        p.gearboxes.values().forEach(g -> sb.append(String.format("• %s [%s] 齿数=%d/%d (%.3f)\n  %s\n",
                g.profileId, formatProvenance(g.provenance), g.gearTeeth, g.pinionTeeth, g.gearRatio, g.provenanceNote)));

        sb.append("\n--- 机械与轮轨 (Mechanicals & Wheel-Rail) ---\n");
        p.mechanicals.values().forEach(m -> sb.append(String.format("• %s [%s]\n  %s\n",
                m.profileId, formatProvenance(m.provenance), m.provenanceNote)));
        p.wheelRails.values().forEach(w -> sb.append(String.format("• %s [%s]\n  %s\n",
                w.profileId, formatProvenance(w.provenance), w.provenanceNote)));

        sb.append("\n--- 参数化气动 (零 Mesh 读取) ---\n");
        p.aerodynamics.values().forEach(a -> sb.append(String.format("• %s [%s] K=%.2f exp=%.2f\n  %s\n",
                a.profileId, formatProvenance(a.provenance), a.noiseCoefficient, a.velocityExponent, a.provenanceNote)));

        sb.append("\n--- 转向架与车体 (Bogies & Carbodies) ---\n");
        p.bogies.values().forEach(b -> sb.append(String.format("• 转向架 %s [%s] 电机数=%d\n  %s\n",
                b.profileId, formatProvenance(b.provenance), b.motorCount, b.provenanceNote)));
        p.carbodies.values().forEach(c -> sb.append(String.format("• 车体 %s [%s]\n  %s\n",
                c.profileId, formatProvenance(c.provenance), c.provenanceNote)));

        sb.append("\n--- 车外线声源 / 环境 / 调音 ---\n");
        sb.append(String.format("• 车外声源 [%s] 按车体、转向架、连接处和升弓位置布置，地面反射系数 %.2f\n",
                formatProvenance(p.exterior.provenance), p.exterior.groundReflectionGain));
        sb.append(String.format("• %d 辆，%.1f m，%d 台牵引电机\n",
                p.defaultCars, simulator.getGraph().getSnapshot().trainLength, p.defaultMotorCount));
        sb.append(String.format("• 环境声景 %s [%s]\n  %s\n",
                p.ambient.profileId, formatProvenance(p.ambient.provenance), p.ambient.provenanceNote));
        sb.append(String.format("• 混音与听感调校 [%s] EQ段数=%d 安全限幅=%.2f\n",
                formatProvenance(p.tuning.provenance), p.tuning.tunedEqBands.size(), p.tuning.limiterThreshold));

        provenanceArea.setText(sb.toString());
        provenanceArea.setCaretPosition(0);
    }

    private void updateProvenanceBanner() {
        VehiclePreset p = engine.getPreset();
        if (p == null) return;
        provenanceBanner.setText(String.format(
                "%s   |   %.1f m   |   %d 台电机   |   迁移核验 %s   |   数据来源 %s",
                p.displayName, simulator.getGraph().getSnapshot().trainLength, p.defaultMotorCount,
                formatTransferability(p.transferability), formatProvenance(p.provenance)));
    }

    private void toggleAudio() {
        if (soundOutput.isRunning()) {
            soundOutput.close();
            playStopBtn.setText("启动音频");
            playStopBtn.setBackground(new Color(36, 130, 82));
        } else {
            try {
                soundOutput.start();
                playStopBtn.setText("停止音频");
                playStopBtn.setBackground(new Color(175, 56, 56));
            } catch (Exception ex) {
                JOptionPane.showMessageDialog(this,
                        "无法打开系统音频输出设备：\n" + ex.getMessage(),
                        "音频设备错误", JOptionPane.ERROR_MESSAGE);
            }
        }
    }

    private void onLoadJson() {
        JFileChooser fc = new JFileChooser();
        fc.setDialogTitle("加载 PrismriverEngine 参数预设 JSON");
        fc.setFileFilter(new FileNameExtensionFilter("PrismriverEngine 预设文件 (*.json)", "json"));
        if (fc.showOpenDialog(this) == JFileChooser.APPROVE_OPTION) {
            try {
                VehiclePreset loaded = ProfileLoader.loadFromFile(fc.getSelectedFile().toPath());
                AudioConfig config = engine.getConfig();
                if (loaded.defaultCars < 1 || loaded.defaultCars > Math.min(config.maxCarriages, config.maxBogies / 2)) {
                    throw new IOException("车厢数量超出音频引擎容量");
                }
                VehicleAcousticGraph.buildFormation(loaded); // validate references before replacing current preset
                formationBox.addItem(loaded);
                formationBox.setSelectedItem(loaded);
            } catch (Exception ex) {
                JOptionPane.showMessageDialog(this, "加载 JSON 失败：\n" + ex.getMessage(),
                        "加载错误", JOptionPane.ERROR_MESSAGE);
            }
        }
    }

    private void onSaveJson() {
        JFileChooser fc = new JFileChooser();
        fc.setDialogTitle("保存当前参数预设 JSON");
        fc.setSelectedFile(new java.io.File(engine.getPreset().id + "_edited.json"));
        if (fc.showSaveDialog(this) == JFileChooser.APPROVE_OPTION) {
            try {
                ProfileLoader.saveToFile(engine.getPreset(), fc.getSelectedFile().toPath());
                JOptionPane.showMessageDialog(this, "已成功保存预设 JSON 至：\n" + fc.getSelectedFile().getAbsolutePath(),
                        "保存成功", JOptionPane.INFORMATION_MESSAGE);
            } catch (Exception ex) {
                JOptionPane.showMessageDialog(this, "保存 JSON 失败：\n" + ex.getMessage(),
                        "保存错误", JOptionPane.ERROR_MESSAGE);
            }
        }
    }

    private void onExportWav() {
        JFileChooser fc = new JFileChooser();
        fc.setDialogTitle("导出 48 kHz 立体声 WAV（通过、站台进出站场景自动导出全程）");
        fc.setSelectedFile(new java.io.File("prismriver_export_" + engine.getOutputMode().name().toLowerCase() + ".wav"));
        if (fc.showSaveDialog(this) == JFileChooser.APPROVE_OPTION) {
            Path out = fc.getSelectedFile().toPath();
            boolean wasRunning = soundOutput.isRunning();
            if (wasRunning) soundOutput.close();
            try {
                int sr = engine.getConfig().sampleRate;
                int block = engine.getConfig().blockSamples;
                boolean completeScene = !meetingCoupler.enabled && simulator.listenerType == ListenerType.EXTERIOR
                        && (simulator.scenario.isConstantSpeedPass() || simulator.scenario.isArrival()
                        || simulator.scenario.isDeparture());
                PrismriverEngine renderer = engine;
                StudioSimulator scene = simulator;
                int totalFrames = sr * 8;
                if (completeScene) {
                    // Start with fresh histories and leave the live simulation untouched.
                    renderer = new PrismriverEngine(engine.getConfig(), engine.getPreset(), simulator.getGraph());
                    renderer.setOutputMode(engine.getOutputMode());
                    renderer.setDopplerMode(engine.getDopplerMode());
                    renderer.setMasterGain(engine.getMasterGain());
                    renderer.setTractionBlowerEnabled(engine.isTractionBlowerEnabled());
                    renderer.setAirCompressorEnabled(engine.isAirCompressorEnabled());
                    renderer.setCurveFlangeIntensity(engine.getCurveFlangeIntensity());
                    for (SourceBus bus : SourceBus.values()) {
                        renderer.setBusMuted(bus, engine.isBusMuted(bus));
                        renderer.setBusSolo(bus, engine.isBusSolo(bus));
                    }
                    scene = simulator.copyForPlatformExport(renderer);
                    totalFrames = scene.platformFrames(sr);
                }
                float[] allStereo = new float[totalFrames * 2];
                float[] tmp = new float[block * 2];
                int rendered = 0;
                float dt = block / (float) sr;
                while (rendered < totalFrames) {
                    scene.stepAndPublish(completeScene && rendered == 0 ? 0 : dt);
                    if (meetingCoupler.enabled) {
                        meetingSimulator.stepAndPublish(dt);
                        meetingCoupler.renderBlock(tmp, block);
                    } else {
                        renderer.renderBlock(tmp, block);
                    }
                    int copyFrames = Math.min(block, totalFrames - rendered);
                    System.arraycopy(tmp, 0, allStereo, rendered * 2, copyFrames * 2);
                    rendered += copyFrames;
                }
                WavExporter.writePcm16Stereo(out, sr, allStereo, totalFrames);
                JOptionPane.showMessageDialog(this, String.format("已导出 %.2f 秒立体声 WAV%n%s", totalFrames / (float) sr, out),
                        "导出完成", JOptionPane.INFORMATION_MESSAGE);
            } catch (Exception ex) {
                JOptionPane.showMessageDialog(this, "WAV 导出失败：\n" + ex.getMessage(),
                        "导出错误", JOptionPane.ERROR_MESSAGE);
            } finally {
                if (wasRunning) {
                    try { soundOutput.start(); } catch (Exception ignored) {}
                }
            }
        }
    }

    private void applyManualSpeedFromUi(float newSpeedKmh, boolean fromSlider) {
        float clamped = Math.max(0.0f, Math.min(500.0f, newSpeedKmh));
        simulator.speedKmh = clamped;
        simulator.scenario = StudioSimulator.Scenario.MANUAL;
        updatingUiFromSim = true;
        try {
            if (scenarioBox.getSelectedItem() != StudioSimulator.Scenario.MANUAL) {
                scenarioBox.setSelectedItem(StudioSimulator.Scenario.MANUAL);
            }
            if (fromSlider) {
                speedSpinner.setValue((double) Math.round(clamped * 10.0f) / 10.0);
            } else {
                speedSlider.setValue(Math.round(clamped * 10.0f));
            }
        } finally {
            updatingUiFromSim = false;
        }
    }

    private void applyManualAccelFromUi(float newAccelMps2) {
        float clamped = Math.max(-2.0f, Math.min(2.0f, newAccelMps2));
        simulator.manualAccelMps2 = clamped;
        simulator.scenario = StudioSimulator.Scenario.MANUAL;
        updatingUiFromSim = true;
        try {
            if (scenarioBox.getSelectedItem() != StudioSimulator.Scenario.MANUAL) {
                scenarioBox.setSelectedItem(StudioSimulator.Scenario.MANUAL);
            }
            accelReadout.setText(formatAccelLabel(clamped));
        } finally {
            updatingUiFromSim = false;
        }
    }

    private static String formatAccelLabel(float a) {
        if (Math.abs(a) < 0.005f) return "0.00 m/s² (定速)";
        return String.format("%+.2f m/s² (%+.1f km/h/s)", a, a * 3.6f);
    }

    private void syncControlsFromSim() {
        updatingUiFromSim = true;
        try {
            if (scenarioBox.getSelectedItem() != simulator.scenario) scenarioBox.setSelectedItem(simulator.scenario);
            mixedChk.setSelected(simulator.mixedBogiesEnabled);
            slipChk.setSelected(simulator.wheelSlipUnit1Enabled);
            if (!speedSlider.getValueIsAdjusting()) {
                speedSlider.setValue(Math.round(simulator.speedKmh * 10.0f));
            }
            speedSpinner.setValue((double) Math.round(simulator.speedKmh * 10.0f) / 10.0);
            if (!accelSlider.getValueIsAdjusting()) {
                accelSlider.setValue(Math.round(simulator.manualAccelMps2 * 100.0f));
            }
            accelReadout.setText(formatAccelLabel(simulator.manualAccelMps2));
            if (!torqueSlider.getValueIsAdjusting()) {
                torqueSlider.setValue(Math.round(simulator.torqueNormalized * 100.0f));
            }
            torqueReadout.setText(Math.round(simulator.torqueNormalized * 100.0f) + "%");
            tractionModeBox.setSelectedItem(simulator.tractionMode);
            listenerTypeBox.setSelectedItem(simulator.listenerType);
            if (!windSlider.getValueIsAdjusting()) windSlider.setValue(Math.round(simulator.ambientWindMps * 10));
            if (!fluxSlider.getValueIsAdjusting()) fluxSlider.setValue(Math.round(simulator.fluxNormalized * 100));
            heightSpinner.setValue(Math.round(simulator.listenerHeight * 10) / 10.0);
            envTypeBox.setSelectedItem(simulator.environmentType);
        } finally {
            updatingUiFromSim = false;
        }
    }

    private void onUiTick() {
        long now = System.nanoTime();
        float dt = Math.min(0.05f, Math.max(0.001f, (now - lastTickNanos) * 1.0e-9f));
        lastTickNanos = now;

        simulator.stepAndPublish(dt);
        meetingSimulator.stepAndPublish(dt);
        Component visible = centerTopTabs.getSelectedComponent();
        if (visible == meetingPanel) meetingPanel.tickRepaint();
        else if (visible == platformTestPanel) platformTestPanel.tickRepaint();
        else trackPanel.repaint();

        // Keep the moving scene and simulation at frame rate. Meter text and
        // slider model changes can cause the entire frame to be laid out again.
        if (now - lastControlsNanos >= 48_000_000L) {
            lastControlsNanos = now;
            if (simulator.scenario != StudioSimulator.Scenario.MANUAL || simulator.manualAccelMps2 != 0
                    || accelSlider.getValue() != 0) syncControlsFromSim();
            if (visible == meetingPanel) meetingPanel.syncLocalControls();
            spectrumPanel.tickAnalysis();
        }
        systemMonitorPanel.tickUpdate();
        if (now - lastMeterNanos < 100_000_000L) return;
        lastMeterNanos = now;

        RenderStats stats = engine.getStats();
        float displayEarP = Math.max(stats.earPressureAmount, meetingCoupler.enabled ? meetingCoupler.vizEarPressureLevel : 0.0f);
        stageBadge.setText("PWM 阶段: " + formatStageName(stats.activeModulationStage)
                + " | " + engine.getOutputMode().name()
                + (displayEarP > 0.05f ? String.format(" | 耳压:%d%%", Math.round(displayEarP * 100)) : ""));
        for (SourceBus bus : SourceBus.values()) {
            int pct = Math.min(100, Math.round(stats.busPeaks[bus.ordinal()] * 140.0f));
            busMeters[bus.ordinal()].setValue(pct);
        }

        RenderStats.TimingSummary ts = stats.computeTimingSummary();
        String ctxInfo;
        if (meetingCoupler.enabled) {
            ctxInfo = String.format("两车交会(相对%.0fkm/h | 合并DSP=%.2fms | %s)",
                    meetingSimulator.getRelativeSpeedKmh(), meetingCoupler.vizCombinedDspMs,
                    meetingCoupler.vizPhaseLabel);
        } else {
            ctxInfo = switch (stats.activeListenerType) {
                case PASSENGER_CABIN -> String.format("客室局部=%d节车厢", stats.resolvedCabinCarriages);
                case DRIVER_CAB -> "驾驶室独立路由";
                case EXTERIOR -> String.format("车外声源=%d | 牵引聚类=%d | 主导配置=%s(%.0f%%)",
                        stats.activeLodSegments, stats.activeTractionClusters,
                        stats.dominantBogieProfile, stats.dominantBogieShare * 100.0f);
            };
        }
        statusLabel.setText(String.format(
                "DSP(256采样/5.33ms): 均值=%.3fms P95=%.3fms P99=%.3fms 峰值=%.3fms 欠载=%d  ||  %s | 环境=%s | 多普勒=%s",
                ts.avgMs, ts.p95Ms, ts.p99Ms, ts.maxMs, ts.underruns, ctxInfo,
                formatEnvironmentType(stats.activeEnvironmentType), formatDopplerMode(engine.getDopplerMode())));
    }

    private static <T> JComboBox<T> makeEnumCombo(T[] values, Function<T, String> formatter) {
        JComboBox<T> box = new JComboBox<>(values);
        box.setFont(uiFont(Font.PLAIN, 12));
        box.setRenderer(new DefaultListCellRenderer() {
            @Override
            public Component getListCellRendererComponent(JList<?> list, Object value, int index,
                                                          boolean isSelected, boolean cellHasFocus) {
                super.getListCellRendererComponent(list, value, index, isSelected, cellHasFocus);
                @SuppressWarnings("unchecked")
                T item = (T) value;
                setText(item != null ? formatter.apply(item) : "");
                setFont(uiFont(Font.PLAIN, 12));
                if (!isSelected) {
                    setBackground(BG_CARD);
                    setForeground(FG_TEXT);
                }
                return this;
            }
        });
        return box;
    }

    private static String formatOutputMode(OutputMode m) {
        return switch (m) {
            case RAW -> "RAW (原始物理)";
            case TUNED -> "TUNED (听感调校)";
        };
    }

    private static String formatListenerType(ListenerType t) {
        return switch (t) {
            case PASSENGER_CABIN -> "客室";
            case DRIVER_CAB -> "驾驶室";
            case EXTERIOR -> "车外";
        };
    }

    private static String formatEnvironmentType(EnvironmentType e) {
        if (e == null) return "高架桥";
        return switch (e) {
            case OPEN_FIELD -> "旷野/路基";
            case VIADUCT -> "高架桥";
            case NOISE_BARRIER -> "声屏障";
            case STATION_PLATFORM -> "站台雨棚";
            case TUNNEL -> "隧道";
        };
    }

    private static String formatDopplerMode(DopplerMode d) {
        return switch (d) {
            case HYBRID -> "混合模式 (推荐)";
            case OSCILLATOR_DOPPLER -> "振荡器多普勒";
            case DELAY_LINE_DOPPLER -> "延迟线多普勒";
        };
    }

    private static String formatTractionMode(TractionMode m) {
        return switch (m) {
            case OFF -> "牵引封锁";
            case HOLD_EXCITED -> "零速励磁保持";
            case TRACTION -> "牵引加速";
            case COASTING -> "惰行滑行";
            case REGEN_BRAKING -> "再生制动";
        };
    }

    private static String formatProvenance(Provenance p) {
        if (p == null) return "未知";
        return switch (p) {
            case MEASURED -> "实测";
            case DERIVED -> "推导";
            case ESTIMATED -> "估算";
            case TUNED -> "调校";
            case UNKNOWN -> "未知";
        };
    }

    private static String formatTransferability(String t) {
        if (t == null) return "未核验";
        if ("unverified".equalsIgnoreCase(t)) return "未核验 (UNVERIFIED)";
        if ("verified".equalsIgnoreCase(t)) return "已核验 (VERIFIED)";
        return t.toUpperCase();
    }

    static String formatStageName(String stage) {
        if (stage == null) return "封锁";
        return switch (stage) {
            case "OFF" -> "封锁";
            case "COASTING" -> "惰行(逆变器关断)";
            case "CULLED" -> "超距裁剪";
            default -> stage;
        };
    }

    private static String shortBusName(SourceBus b) {
        return switch (b) {
            case ELECTROMAGNETIC -> "VVVF 电磁";
            case MOTOR_MECHANICAL -> "电机机械";
            case GEARBOX -> "牵引齿轮箱";
            case WHEEL_RAIL -> "轮轨滚动";
            case AERODYNAMIC -> "气动风噪";
            case AUXILIARY -> "客室空调";
            case AMBIENT -> "环境声景";
            case BRAKE -> "制动摩擦与阀门";
        };
    }

    private static void addSectionHeader(JPanel panel, String text, Color color) {
        JLabel hdr = new JLabel(text);
        hdr.setForeground(color);
        hdr.setFont(uiFont(Font.BOLD, 12));
        hdr.setAlignmentX(Component.LEFT_ALIGNMENT);
        panel.add(hdr);
        panel.add(Box.createVerticalStrut(4));
    }

    private static JPanel makeCard() {
        JPanel card = new JPanel(new GridLayout(0, 1, 2, 2));
        card.setBackground(BG_CARD);
        card.setBorder(BorderFactory.createCompoundBorder(
                BorderFactory.createLineBorder(new Color(52, 62, 78)),
                BorderFactory.createEmptyBorder(5, 6, 5, 6)));
        card.setAlignmentX(Component.LEFT_ALIGNMENT);
        return card;
    }

    private static JLabel makeBoldLabel(String text) {
        JLabel l = new JLabel(text);
        l.setForeground(FG_TEXT);
        l.setFont(uiFont(Font.BOLD, 12));
        return l;
    }

    private static JButton makeButton(String text, Color bg) {
        JButton b = new JButton(text);
        b.setBackground(bg);
        b.setForeground(Color.WHITE);
        b.setFont(uiFont(Font.BOLD, 12));
        b.setFocusPainted(false);
        b.setOpaque(true);
        b.setBorderPainted(false);
        b.setBorder(BorderFactory.createEmptyBorder(5, 10, 5, 10));
        return b;
    }

    private static JButton makeMiniButton(String text, Color bg) {
        JButton b = new JButton(text);
        b.setBackground(bg);
        b.setForeground(Color.WHITE);
        b.setFont(uiFont(Font.PLAIN, 11));
        b.setFocusPainted(false);
        b.setOpaque(true);
        b.setBorderPainted(false);
        b.setBorder(BorderFactory.createEmptyBorder(3, 4, 3, 4));
        return b;
    }

    private static JLabel makeMutedLabel(String text) {
        JLabel l = new JLabel(text);
        l.setForeground(FG_MUTED);
        l.setFont(uiFont(Font.PLAIN, 12));
        return l;
    }

    private static JLabel makeValueLabel(String text) {
        JLabel l = new JLabel(text, JLabel.RIGHT);
        l.setForeground(FG_TEXT);
        l.setFont(uiFont(Font.BOLD, 12));
        return l;
    }

    private static CustomSlider makeSlider(int min, int max, int val) {
        CustomSlider s = new CustomSlider(min, max, val);
        s.setOpaque(false);
        s.setMinimumSize(new Dimension(40, 22));
        s.setPreferredSize(new Dimension(80, 22));
        return s;
    }

    private static final class CustomSlider extends JSlider {
        CustomSlider(int min, int max, int val) { super(min, max, val); }
    }

    private static final class ScrollableColumnPanel extends JPanel implements Scrollable {
        @Override
        public Dimension getPreferredScrollableViewportSize() {
            return getPreferredSize();
        }

        @Override
        public int getScrollableUnitIncrement(Rectangle visibleRect, int orientation, int direction) {
            return 16;
        }

        @Override
        public int getScrollableBlockIncrement(Rectangle visibleRect, int orientation, int direction) {
            return Math.max(32, visibleRect.height - 24);
        }

        @Override
        public boolean getScrollableTracksViewportWidth() {
            return true;
        }

        @Override
        public boolean getScrollableTracksViewportHeight() {
            return false;
        }
    }

    private static JCheckBox makeCheckBox(String text, boolean selected) {
        JCheckBox c = new JCheckBox(text, selected);
        c.setOpaque(false);
        c.setForeground(FG_TEXT);
        c.setFont(uiFont(Font.PLAIN, 12));
        return c;
    }

    private static TitledBorder makeTitledBorder(String title) {
        TitledBorder tb = BorderFactory.createTitledBorder(
                BorderFactory.createLineBorder(new Color(48, 58, 74)), title);
        tb.setTitleColor(ACCENT_CYAN);
        tb.setTitleFont(uiFont(Font.BOLD, 12));
        return tb;
    }

    public static void main(String[] args) {
        System.setProperty("apple.laf.useScreenMenuBar", "true");
        System.setProperty("apple.awt.application.name", "PrismriverEngine 列车声学调试台");
        try {
            UIManager.setLookAndFeel(UIManager.getCrossPlatformLookAndFeelClassName());
            Font baseFont = uiFont(Font.PLAIN, 12);
            UIManager.put("Panel.background", BG_PANEL);
            UIManager.put("ComboBox.background", BG_CARD);
            UIManager.put("ComboBox.foreground", FG_TEXT);
            UIManager.put("TabbedPane.background", BG_PANEL);
            UIManager.put("TabbedPane.foreground", FG_TEXT);
            UIManager.put("TabbedPane.selected", new Color(46, 98, 156));
            UIManager.put("TabbedPane.contentAreaColor", BG_PANEL);
            UIManager.put("TabbedPane.focus", new Color(64, 200, 255));
            UIManager.put("Label.font", baseFont);
            UIManager.put("Button.font", baseFont);
            UIManager.put("CheckBox.font", baseFont);
            UIManager.put("ComboBox.font", baseFont);
            UIManager.put("TabbedPane.font", baseFont);
            UIManager.put("OptionPane.messageFont", baseFont);
            UIManager.put("OptionPane.buttonFont", baseFont);
        } catch (Exception ignored) {}

        SwingUtilities.invokeLater(() -> {
            try {
                PrismriverStudioApp app = new PrismriverStudioApp();
                app.setVisible(true);
            } catch (Exception e) {
                e.printStackTrace();
                JOptionPane.showMessageDialog(null, "启动失败：" + e.getMessage(),
                        "PrismriverEngine 列车声学调试台", JOptionPane.ERROR_MESSAGE);
            }
        });
    }
}
