package willow.train.prismriver.studio;

import willow.train.prismriver.api.ListenerType;
import willow.train.prismriver.dsp.FastMath;
import willow.train.prismriver.graph.VehicleAcousticGraph;
import willow.train.prismriver.propagation.FiniteLineSource;
import willow.train.prismriver.runtime.PrismriverEngine;

import javax.swing.JPanel;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Rectangle2D;
import java.awt.geom.RoundRectangle2D;

/**
 * Interactive 2D top-down visualizer of the 16-car CRH consist, mixed bogies,
 * cabin adjacency window, exterior finite line-source LOD segments (color-coded by Doppler ratio),
 * and draggable Listener position.
 */
public final class TrackVisualizerPanel extends JPanel {

    private final PrismriverEngine engine;
    private final StudioSimulator sim;
    private boolean draggingListener = false;

    public TrackVisualizerPanel(PrismriverEngine engine, StudioSimulator sim) {
        this.engine = engine;
        this.sim = sim;
        setPreferredSize(new Dimension(640, 210));
        setBackground(new Color(16, 20, 28));

        MouseAdapter ma = new MouseAdapter() {
            @Override
            public void mousePressed(MouseEvent e) {
                handlePointer(e.getX(), e.getY(), true);
            }

            @Override
            public void mouseDragged(MouseEvent e) {
                if (draggingListener) {
                    handlePointer(e.getX(), e.getY(), false);
                }
            }

            @Override
            public void mouseReleased(MouseEvent e) {
                draggingListener = false;
            }
        };
        addMouseListener(ma);
        addMouseMotionListener(ma);
    }

    private void handlePointer(int mx, int my, boolean isPress) {
        int w = getWidth();
        int h = getHeight();
        float centerX = w * 0.5f;
        float trackY = h * 0.52f;
        float pxPerMeter = Math.max(0.7f, (w - 40.0f) / 680.0f);

        if (sim.listenerType == ListenerType.EXTERIOR) {
            draggingListener = true;
            float worldX = (mx - centerX) / pxPerMeter;
            float worldZ = (my - trackY) / (pxPerMeter * 2.2f);
            sim.listenerExtX = FastMath.clamp(worldX, -320.0f, 320.0f);
            sim.listenerExtZ = FastMath.clamp(worldZ, -180.0f, 180.0f);
            repaint();
        } else if (isPress) {
            // Click a carriage to move listener inside that carriage
            VehicleAcousticGraph g = sim.getGraph();
            if (g == null) return;
            int n = g.getCarriages().size();
            var topo = g.getSnapshot();
            float fromHead = topo.trainLength * 0.5f - (mx - centerX) / pxPerMeter;
            int idx = 0;
            while (idx < n && fromHead > topo.centerFromHead[idx] + topo.carriageLengths[idx] * 0.5f) idx++;
            if (fromHead >= 0 && idx < n) {
                sim.listenerCarriageIndex = idx;
                repaint();
            }
        }
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        int w = getWidth();
        int h = getHeight();
        float centerX = w * 0.5f;
        float trackY = h * 0.52f;
        float pxPerMeter = Math.max(0.7f, (w - 40.0f) / 680.0f);

        // Background track grid
        g2.setColor(new Color(28, 34, 46));
        for (int d = -300; d <= 300; d += 50) {
            int gx = (int) (centerX + d * pxPerMeter);
            g2.drawLine(gx, 24, gx, h - 14);
        }
        // Track rails
        g2.setColor(new Color(72, 82, 98));
        g2.drawLine(12, (int) trackY - 3, w - 12, (int) trackY - 3);
        g2.drawLine(12, (int) trackY + 3, w - 12, (int) trackY + 3);

        VehicleAcousticGraph graph = sim.getGraph();
        if (graph == null) return;
        int n = graph.getCarriages().size();
        VehicleAcousticGraph.TopologySnapshot topo = graph.getSnapshot();
        // In interior modes center camera on train; in exterior mode center camera on world X=0
        float cameraCenterX = (sim.listenerType == ListenerType.EXTERIOR)
                ? 0.0f
                : (sim.trainHeadX - topo.trainLength * 0.5f);

        int carH = 18;
        RoundRectangle2D.Float coach = new RoundRectangle2D.Float();
        Rectangle2D.Float roof = new Rectangle2D.Float();

        for (int c = 0; c < n; c++) {
            VehicleAcousticGraph.CarriageNode cn = graph.getCarriages().get(c);
            float carW = Math.max(6, cn.lengthMeters * pxPerMeter - 2);
            float worldX = sim.trainHeadX - topo.centerFromHead[c];
            float sx = centerX + (worldX - cameraCenterX) * pxPerMeter - carW * .5f;
            int sy = (int) trackY - carH / 2;

            boolean isTrailer = (c == 0 || c == n - 1);
            boolean isMixedAlt = sim.mixedBogiesEnabled && (c == 3 || c == 4 || c == 5);
            boolean isListenerCar = (sim.listenerType == ListenerType.PASSENGER_CABIN && c == sim.listenerCarriageIndex)
                    || (sim.listenerType == ListenerType.DRIVER_CAB && c == 0);
            boolean isAdjacentCar = false;
            if (sim.listenerType == ListenerType.PASSENGER_CABIN
                    && sim.listenerCarriageIndex >= 0 && sim.listenerCarriageIndex < topo.carriageCount) {
                int[] adj = topo.adjacentCarriages[sim.listenerCarriageIndex];
                for (int nb : adj) {
                    if (nb == c) {
                        isAdjacentCar = true;
                        break;
                    }
                }
            }

            if (isMixedAlt) {
                g2.setColor(new Color(180, 115, 45));
            } else if (isTrailer) {
                g2.setColor(new Color(95, 112, 138));
            } else {
                g2.setColor(new Color(55, 130, 200));
            }
            coach.setRoundRect(sx, sy, carW, carH, 4, 4);
            g2.fill(coach);

            if (isListenerCar) {
                g2.setColor(new Color(95, 255, 165));
                g2.setStroke(new BasicStroke(2.2f));
                coach.setRoundRect(sx - 1, sy - 1, carW + 2, carH + 2, 5, 5);
                g2.draw(coach);
                g2.setStroke(new BasicStroke(1.0f));
            } else if (isAdjacentCar) {
                g2.setColor(new Color(255, 220, 90));
                coach.setRoundRect(sx - 1, sy - 1, carW + 2, carH + 2, 5, 5);
                g2.draw(coach);
            }

            // Pantograph indicator dot
            if (sim.roofPantographsEnabled && cn.roofRaised) {
                g2.setColor(new Color(255, 190, 60));
                roof.setRect(sx + carW / 2 - 2, sy - 4, 4, 3);
                g2.fill(roof);
            }
        }

        // Exterior finite line source segments & Listener marker
        if (sim.listenerType == ListenerType.EXTERIOR) {
            FiniteLineSource fls = engine.getExteriorLineSource();
            int lod = fls.getActiveLodSegments();
            int lisSx = (int) (centerX + (sim.listenerExtX - cameraCenterX) * pxPerMeter);
            int lisSy = (int) (trackY + sim.listenerExtZ * pxPerMeter * 2.2f);

            Line2D.Float ray = new Line2D.Float();
            Ellipse2D.Float dot = new Ellipse2D.Float();
            for (int s = 0; s < lod; s++) {
                float wgt = fls.vizSegWeight[s];
                if (wgt <= 1.0e-4f) continue;
                float segSx = centerX + (sim.trainHeadX + fls.vizOffsetFromNoseX[s] - cameraCenterX) * pxPerMeter;
                int segSy = (int) trackY + switch (fls.vizSegKind[s]) {
                    case CAVITY -> 14;
                    case BODY -> -15;
                    case GAP -> -24;
                    case ROOF -> -35;
                    case NOSE, WAKE -> 0;
                };
                float dop = fls.vizSegDoppler[s];
                Color dopColor = dop >= 1.0f
                        ? new Color(70, 215, 255, 190)   // Approaching -> blue/cyan pitch up
                        : new Color(255, 110, 95, 190);  // Receding -> coral/red pitch down
                g2.setColor(new Color(dopColor.getRed(), dopColor.getGreen(), dopColor.getBlue(), Math.min(100, 10 + Math.round(wgt * 180))));
                ray.setLine(segSx, segSy, lisSx, lisSy);
                g2.draw(ray);
                g2.setColor(dopColor);
                int radius = Math.min(5, 2 + Math.round(wgt * 8));
                dot.setFrame(segSx - radius, segSy - radius, radius * 2, radius * 2);
                g2.fill(dot);
            }

            // Listener icon
            g2.setColor(new Color(100, 255, 160));
            g2.fillOval(lisSx - 6, lisSy - 6, 12, 12);
            g2.setColor(Color.WHITE);
            g2.drawOval(lisSx - 6, lisSy - 6, 12, 12);
            g2.setFont(PrismriverStudioApp.uiFont(Font.BOLD, 11));
            g2.drawString(String.format("听音者 (%.0fm, %.0fm)", sim.listenerExtX, sim.listenerExtZ),
                    lisSx + 10, lisSy + 4);
        }

        // Header info overlay
        g2.setFont(PrismriverStudioApp.uiFont(Font.PLAIN, 12));
        g2.setColor(new Color(205, 220, 240));
        String title = switch (sim.listenerType) {
            case PASSENGER_CABIN -> String.format("轨道俯视图 [客室 %d号车] — 点击车厢切换位置 | 绿框=本车厢，黄框=相邻车厢 (O(1) 局部 VVVF)", sim.listenerCarriageIndex + 1);
            case DRIVER_CAB -> "轨道俯视图 [驾驶室 1号车] — 独立驾驶室声学滤波与车头气动噪声平衡";
            case EXTERIOR -> String.format("轨道俯视图 [车外] — 拖动绿点移动听音者 | 声源 %d 处 | 青=接近(+Hz)，红=远离(-Hz)",
                    engine.getExteriorLineSource().getActiveLodSegments());
        };
        g2.drawString(title, 12, 16);

        // Speed & direction badge
        g2.setColor(new Color(140, 170, 200));
        g2.drawString(String.format("车速 = %.1f km/h (%.1f m/s，马赫 %.3f)%s   >>>",
                sim.speedKmh, sim.speedKmh / 3.6f, (sim.speedKmh / 3.6f) / 343.0f,
                sim.decoupledAtMid ? "  [5-6号车已解编]" : ""), 12, h - 6);
    }
}
