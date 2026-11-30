package sgm;

import java.nio.file.*;
import java.util.*;
import org.opencv.core.*;
import org.opencv.imgcodecs.Imgcodecs;

/**
 * --component-alignment (ComponentAlignment): the surface fit of a camera block that shares no tie
 * points with the main block. Synthetic terrain with relief (a mound, a ditch, walls, rolling
 * ground); the second block's tie points sample the same terrain displaced by a known similarity
 * (metres of shift, a fraction of a degree, a scale error), as a GPS-only merge of two flights
 * would leave them, plus points outside the main block. Checks the eigen solver and k-d tree, the
 * recovered placement, that cameras move with their points, and that a connected block, --component-
 * alignment off, --registration-recovery off and supplied orientations change nothing.
 */
final class ComponentAlignmentRegression {
  private static int checks;

  private static void check(boolean ok, String message) {
    checks++;
    if (!ok) throw new AssertionError(message);
  }

  public static void main(String[] args) throws Exception {
    nu.pattern.OpenCV.loadLocally();
    System.out.println("PASS component alignment: " + run(Files.createTempDirectory("component-alignment")));
  }

  static double terrain(double x, double y) {
    double r = Math.hypot(x - 5, y + 8);
    double mound = 4 * Math.exp(-r * r / (2 * 25 * 25));
    double ditch = -2 * Math.exp(-Math.pow(r - 40, 2) / (2 * 4 * 4));
    double wall = Math.abs(x + 10) < .8 && Math.abs(y) < 20 ? 1.5 : 0;
    return mound + ditch + wall + .6 * Math.sin(x / 13) * Math.cos(y / 17);
  }

  /** x' = s R x + t. */
  static double[] move(double[] x, double s, double[] r, double[] t) {
    return Math3.add(Math3.times(Math3.mv(r, x), s), t);
  }

  static int run(Path dir) throws Exception {
    checks = 0;
    // Eigen decomposition of a symmetric matrix.
    {
      double[] r = Math3.rotation(new double[] {.3, -.2, .5});
      double[] d = {1, 0, 0, 0, 4, 0, 0, 0, 9};
      double[] m = Math3.mul(Math3.mul(r, d), Math3.transpose(r));
      double[][] e = ComponentAlignment.symmetricEigen(m);
      check(Math.abs(e[0][0] - 1) < 1e-9 && Math.abs(e[0][1] - 4) < 1e-9 && Math.abs(e[0][2] - 9) < 1e-9, "eigenvalues ascending");
      double[] v = e[1], mv = Math3.mv(m, v);
      check(Math3.norm(Math3.sub(mv, Math3.times(v, e[0][0]))) < 1e-9 && Math.abs(Math3.norm(v) - 1) < 1e-12, "eigenvector");
    }
    // k-d tree against brute force.
    {
      Random random = new Random(5);
      double[][] p = new double[3000][];
      for (int i = 0; i < p.length; i++) p[i] = new double[] {random.nextGaussian() * 50, random.nextGaussian() * 50, random.nextGaussian() * 5};
      ComponentAlignment.KdTree tree = new ComponentAlignment.KdTree(p);
      boolean same = true;
      for (int q = 0; q < 200; q++) {
        double[] x = {random.nextGaussian() * 60, random.nextGaussian() * 60, random.nextGaussian() * 6};
        Integer[] order = new Integer[p.length];
        for (int i = 0; i < p.length; i++) order[i] = i;
        Arrays.sort(order, Comparator.comparingDouble(i -> Math3.norm(Math3.sub(p[i], x))));
        int[] k = tree.nearest(x, 5);
        for (int j = 0; j < 5; j++) same &= Math3.norm(Math3.sub(p[k[j]], x)) == Math3.norm(Math3.sub(p[order[j]], x));
      }
      check(same, "k-d tree nearest neighbours equal brute force");
    }
    // Synthetic blocks: main tie points over a 200 m square, second block over its middle and beyond.
    Random random = new Random(11);
    List<double[]> mainPoints = new ArrayList<>(), truePoints = new ArrayList<>();
    for (int i = 0; i < 20000; i++) {
      double x = -100 + 200 * random.nextDouble(), y = -100 + 200 * random.nextDouble();
      mainPoints.add(new double[] {x, y, terrain(x, y) + .02 * random.nextGaussian()});
    }
    for (int i = 0; i < 6000; i++) {
      double x = -60 + 120 * random.nextDouble(), y = -60 + 120 * random.nextDouble();
      truePoints.add(new double[] {x, y, terrain(x, y) + .02 * random.nextGaussian()});
    }
    for (int i = 0; i < 1500; i++) {
      // Beyond the main block (an oblique view reaches past the nadir grid).
      double x = 110 + 60 * random.nextDouble(), y = -80 + 160 * random.nextDouble();
      truePoints.add(new double[] {x, y, terrain(x, y)});
    }
    double scale = 1.004;
    double[] rotation = Math3.rotation(new double[] {Math.toRadians(.3), Math.toRadians(-.2), Math.toRadians(.6)});
    double[] shift = {2.4, -1.7, 1.3};
    // The GPS placement: the true surface moved by the error.
    double[][] displaced = new double[truePoints.size()][];
    for (int i = 0; i < displaced.length; i++) displaced[i] = move(truePoints.get(i), scale, rotation, shift);
    {
      ComponentAlignment.Surface surface = new ComponentAlignment.Surface(mainPoints);
      ComponentAlignment.Fit fit = ComponentAlignment.fit(displaced, surface);
      double worst = 0;
      for (int i = 0; i < 6000; i++) worst = Math.max(worst, Math3.norm(Math3.sub(fit.apply(displaced[i]), truePoints.get(i))));
      check(worst < .05, "surface fit recovers the placement (worst error " + worst + " m)");
      check(fit.median < .03 && fit.medianBefore > .5 && fit.pairs >= fit.pairsBefore && fit.improved(),
          "fit statistics: on surface " + fit.pairsBefore + " -> " + fit.pairs + ", plane median " + fit.medianBefore + " -> " + fit.median);
      check(Math.abs(fit.s * scale - 1) < 5e-4, "scale recovered (" + fit.s * scale + ")");
    }
    // The whole step on frames: a main block of 6 cameras, a second block of 4 that shares no tie point.
    Path image = dir.resolve("blank.png");
    Files.createDirectories(dir);
    Mat blank = new Mat(48, 64, CvType.CV_8U, new Scalar(0));
    Imgcodecs.imwrite(image.toString(), blank);
    blank.release();
    Calibration calibration = new Calibration(60, 60, 31.5, 23.5, new double[5], 64, 48);
    Options o = TestSupport.options();
    o.output = dir.resolve("out");
    o.registrationRecovery = "on";
    List<ImageFrame> frames = new ArrayList<>();
    double[][] trueCentres = new double[10][];
    for (int i = 0; i < 10; i++) {
      ImageFrame f = new ImageFrame(i, image, calibration, o, true);
      f.camera.registered = true;
      f.camera.rotation = Math3.rotation(new double[] {Math.PI, 0, .1 * i});
      trueCentres[i] = new double[] {-80 + 18 * i, 10 * Math.sin(i), 60};
      double[] c = i < 6 ? trueCentres[i] : move(trueCentres[i], scale, rotation, shift);
      f.camera.rotation = i < 6 ? f.camera.rotation : Math3.mul(f.camera.rotation, Math3.transpose(rotation));
      f.camera.translation = Math3.times(Math3.mv(f.camera.rotation, c), -1);
      frames.add(f);
    }
    List<FeatureTracks.Track> tracks = new ArrayList<>();
    for (int i = 0; i < mainPoints.size(); i++) {
      FeatureTracks.Track t = new FeatureTracks.Track();
      t.point = mainPoints.get(i).clone();
      t.observations.add(new FeatureTracks.Observation(i % 6, i));
      t.observations.add(new FeatureTracks.Observation((i + 1) % 6, i));
      tracks.add(t);
    }
    int firstSecond = tracks.size();
    for (int i = 0; i < displaced.length; i++) {
      FeatureTracks.Track t = new FeatureTracks.Track();
      t.point = displaced[i].clone();
      t.observations.add(new FeatureTracks.Observation(6 + i % 4, i));
      t.observations.add(new FeatureTracks.Observation(6 + (i + 1) % 4, i));
      tracks.add(t);
    }
    // Inactive cases change nothing.
    for (String variant : new String[] {"off", "recovery-off", "supplied"}) {
      Options v = o.copy();
      if (variant.equals("off")) v.componentAlignment = "off";
      if (variant.equals("recovery-off")) v.registrationRecovery = "off";
      if (variant.equals("supplied")) v.orientationInput = dir.resolve("block.prj");
      String before = digest(frames, tracks);
      check(ComponentAlignment.run(frames, tracks, v, null) == null && before.equals(digest(frames, tracks)),
          "no change with " + variant);
    }
    {
      // One connected block: a track joining the two blocks makes them one part.
      FeatureTracks.Track bridge = new FeatureTracks.Track();
      bridge.point = new double[] {0, 0, 0};
      bridge.observations.add(new FeatureTracks.Observation(0, 0));
      bridge.observations.add(new FeatureTracks.Observation(7, 0));
      List<FeatureTracks.Track> joined = new ArrayList<>(tracks);
      joined.add(bridge);
      String before = digest(frames, joined);
      check(ComponentAlignment.run(frames, joined, o, null) == null && before.equals(digest(frames, joined)),
          "a connected block is not changed");
    }
    Map<String, Object> report = ComponentAlignment.run(frames, tracks, o, dir.resolve("component_alignment.json"));
    check(report != null && Files.exists(dir.resolve("component_alignment.json")), "report written");
    double worstCamera = 0, worstPoint = 0;
    for (int i = 6; i < 10; i++) worstCamera = Math.max(worstCamera, Math3.norm(Math3.sub(frames.get(i).camera.center(), trueCentres[i])));
    for (int i = 0; i < 6; i++) check(Math3.norm(Math3.sub(frames.get(i).camera.center(), trueCentres[i])) < 1e-9, "main block camera " + i + " unchanged");
    for (int i = 0; i < 6000; i++)
      worstPoint = Math.max(worstPoint, Math3.norm(Math3.sub(tracks.get(firstSecond + i).point, truePoints.get(i))));
    check(worstCamera < .1, "second block cameras moved into place (worst " + worstCamera + " m)");
    check(worstPoint < .05, "second block tie points moved into place (worst " + worstPoint + " m)");
    // Camera orientation follows: the true camera rotation is restored.
    double[] r6 = Math3.rotation(new double[] {Math.PI, 0, .6});
    double orientation = 0;
    for (int k = 0; k < 9; k++) orientation = Math.max(orientation, Math.abs(frames.get(6).camera.rotation[k] - r6[k]));
    check(orientation < 1e-3, "second block camera orientation restored (" + orientation + ")");
    // Options.
    check(Options.parse(new String[] {"-i", dir.toString(), "--component-alignment", "off"}).componentAlignment.equals("off"), "option off");
    check(Options.parse(new String[] {"-i", dir.toString()}).componentAlignment.equals("auto"), "option default auto");
    boolean rejected = false;
    try {
      Options.parse(new String[] {"-i", dir.toString(), "--component-alignment", "on"});
    } catch (IllegalArgumentException e) {
      rejected = true;
    }
    check(rejected, "option value checked");
    return checks;
  }

  static String digest(List<ImageFrame> frames, List<FeatureTracks.Track> tracks) {
    StringBuilder b = new StringBuilder();
    for (ImageFrame f : frames) b.append(Arrays.toString(f.camera.rotation)).append(Arrays.toString(f.camera.translation));
    for (FeatureTracks.Track t : tracks) b.append(Arrays.toString(t.point));
    return Integer.toHexString(b.toString().hashCode()) + ":" + b.length();
  }
}
