package sgm;

import java.io.IOException;
import java.nio.file.*;
import java.util.*;

/**
 * Surface fit of separately registered camera blocks (--component-alignment).
 *
 * <p>--registration-recovery can merge a model that shares no tie points with the main model
 * through GPS positions only (for example an oblique orbit next to a nadir grid: the two views
 * of the same ground have no common features). The GPS-weighted adjustment then keeps each block
 * on its own GPS, and GPS of two flights disagrees by metres, so the fused surfaces would not meet.
 * After georeferencing, each such block (a connected part of the camera/tie-point graph that is
 * not the largest) is moved by a similarity transform (rotation, translation, scale) that fits its
 * tie points onto the surface of the largest block's tie points: robust point-to-plane ICP with
 * shrinking correspondence distances, damped towards the GPS placement. A fit without enough
 * overlap keeps the GPS placement. Report: 04_geometry/component_alignment.json.
 *
 * <p>A block that is one connected part does nothing, so ordinary runs are unchanged.
 */
final class ComponentAlignment {
  private ComponentAlignment() {}

  static final int MIN_CAMERAS = 3, MIN_POINTS = 50, MIN_PAIRS = 30, NORMAL_NEIGHBOURS = 12, CHUNK = 4096;
  /** Source points farther than this many reference spacings from the main surface take no part. */
  static final double SEARCH_SPACINGS = 100;

  /** Whether the step runs: auto = with --registration-recovery on and estimated (not supplied) poses. */
  static boolean active(Options o) {
    return o.componentAlignment.equals("auto") && o.registrationRecovery.equals("on") && o.poses == null
        && o.orientationInput == null;
  }

  static double dot(double[] a, double[] b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  static double[] cross(double[] a, double[] b) {
    return new double[] {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
  }

  /**
   * Eigen decomposition of a symmetric 3x3 matrix (row-major) by Jacobi rotations: row 0 = the
   * eigenvalues in ascending order, rows 1..3 = the matching unit eigenvectors.
   */
  static double[][] symmetricEigen(double[] m) {
    double[][] a = {{m[0], m[1], m[2]}, {m[3], m[4], m[5]}, {m[6], m[7], m[8]}};
    double[][] v = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int sweep = 0; sweep < 50; sweep++) {
      double off = Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]);
      if (off < 1e-30) break;
      for (int p = 0; p < 2; p++)
        for (int q = p + 1; q < 3; q++) {
          if (Math.abs(a[p][q]) < 1e-300) continue;
          double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
          double t = Math.signum(theta) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
          if (theta == 0) t = 1;
          double c = 1 / Math.sqrt(t * t + 1), s = t * c;
          for (int k = 0; k < 3; k++) {
            double akp = a[k][p], akq = a[k][q];
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
          }
          for (int k = 0; k < 3; k++) {
            double apk = a[p][k], aqk = a[q][k];
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
          }
          for (int k = 0; k < 3; k++) {
            double vkp = v[k][p], vkq = v[k][q];
            v[k][p] = c * vkp - s * vkq;
            v[k][q] = s * vkp + c * vkq;
          }
        }
    }
    Integer[] order = {0, 1, 2};
    Arrays.sort(order, Comparator.comparingDouble(i -> a[i][i]));
    double[][] out = new double[4][];
    out[0] = new double[] {a[order[0]][order[0]], a[order[1]][order[1]], a[order[2]][order[2]]};
    for (int i = 0; i < 3; i++) out[i + 1] = new double[] {v[0][order[i]], v[1][order[i]], v[2][order[i]]};
    return out;
  }

  static Map<String, Object> run(List<ImageFrame> frames, List<FeatureTracks.Track> tracks, Options o, Path report)
      throws IOException {
    if (!active(o)) return null;
    int n = frames.size();
    int[] parent = new int[n];
    for (int i = 0; i < n; i++) parent[i] = i;
    for (FeatureTracks.Track t : tracks) {
      if (t.point == null) continue;
      int first = -1;
      for (FeatureTracks.Observation ob : t.observations) {
        if (ob.image >= n || !frames.get(ob.image).camera.registered) continue;
        if (first < 0) first = ob.image;
        else union(parent, first, ob.image);
      }
    }
    Map<Integer, List<Integer>> parts = new TreeMap<>();
    for (int i = 0; i < n; i++)
      if (frames.get(i).camera.registered) parts.computeIfAbsent(find(parent, i), k -> new ArrayList<>()).add(i);
    if (parts.size() < 2) return null;
    int main = parts.entrySet().stream()
        .max(Comparator.comparingInt((Map.Entry<Integer, List<Integer>> e) -> e.getValue().size())
            .thenComparing(e -> -e.getKey()))
        .get().getKey();
    Map<Integer, List<double[]>> points = new HashMap<>();
    Map<Integer, List<FeatureTracks.Track>> owned = new HashMap<>();
    for (FeatureTracks.Track t : tracks) {
      if (t.point == null) continue;
      for (FeatureTracks.Observation ob : t.observations) {
        if (ob.image >= n || !frames.get(ob.image).camera.registered) continue;
        int root = find(parent, ob.image);
        points.computeIfAbsent(root, k -> new ArrayList<>()).add(t.point);
        owned.computeIfAbsent(root, k -> new ArrayList<>()).add(t);
        break;
      }
    }
    List<double[]> reference = points.getOrDefault(main, List.of());
    List<Object> blocks = new ArrayList<>();
    Map<String, Object> out = new LinkedHashMap<>();
    out.put("components", parts.size());
    out.put("main_cameras", parts.get(main).size());
    out.put("main_points", reference.size());
    out.put("blocks", blocks);
    if (reference.size() < MIN_POINTS) {
      out.put("note", "the main block has too few tie points for a surface fit");
      write(report, out);
      return out;
    }
    Surface surface = new Surface(reference);
    for (var e : parts.entrySet()) {
      if (e.getKey() == main) continue;
      List<Integer> cams = e.getValue();
      List<FeatureTracks.Track> own = owned.getOrDefault(e.getKey(), List.of());
      Map<String, Object> b = new LinkedHashMap<>();
      b.put("cameras", cams.size());
      b.put("first_image", frames.get(cams.get(0)).path.getFileName().toString());
      b.put("points", own.size());
      blocks.add(b);
      if (cams.size() < MIN_CAMERAS || own.size() < MIN_POINTS) {
        b.put("applied", false);
        b.put("reason", "too few cameras or tie points");
        continue;
      }
      double[][] src = new double[own.size()][];
      for (int i = 0; i < src.length; i++) src[i] = own.get(i).point.clone();
      Fit fit = fit(src, surface);
      b.put("reference_spacing", surface.spacing);
      b.put("final_reach", fit.reach);
      b.put("points_on_surface_before", fit.pairsBefore);
      b.put("points_on_surface_after", fit.pairs);
      b.put("plane_rms_before", fit.rmsBefore);
      b.put("plane_rms_after", fit.rms);
      b.put("plane_median_before", fit.medianBefore);
      b.put("plane_median_after", fit.median);
      b.put("shift", fit.shift());
      b.put("rotation_degrees", Math.toDegrees(fit.angle()));
      b.put("scale", fit.s);
      boolean ok = fit.improved();
      b.put("applied", ok);
      if (!ok) {
        b.put("reason", fit.pairs < MIN_PAIRS ? "too little overlap with the main block" : "the fit did not improve the GPS placement");
        System.out.printf(Locale.ROOT, "Component alignment: block of %d cameras kept on GPS (%s)%n", cams.size(), b.get("reason"));
        continue;
      }
      for (int i : cams) {
        Camera c = frames.get(i).camera;
        double[] centre = fit.apply(c.center());
        c.rotation = Math3.mul(c.rotation, Math3.transpose(fit.r));
        c.translation = Math3.times(Math3.mv(c.rotation, centre), -1);
      }
      for (FeatureTracks.Track t : own) t.point = fit.apply(t.point);
      System.out.printf(Locale.ROOT,
          "Component alignment: block of %d cameras (%d tie points) fitted onto the main block's surface: shift %.2f, rotation %.3f deg, scale %.5f;"
              + " tie points on the surface (within %.2f) %d -> %d, plane residual median %.3f -> %.3f%n",
          cams.size(), own.size(), Math3.norm(fit.shift()), Math.toDegrees(fit.angle()), fit.s, fit.reach,
          fit.pairsBefore, fit.pairs, fit.medianBefore, fit.median);
    }
    write(report, out);
    return out;
  }

  static void write(Path report, Map<String, Object> out) throws IOException {
    if (report == null) return;
    Files.createDirectories(report.getParent());
    Json.write(report, out);
  }

  private static int find(int[] p, int i) {
    while (p[i] != i) i = p[i] = p[p[i]];
    return i;
  }

  private static void union(int[] p, int a, int b) {
    a = find(p, a);
    b = find(p, b);
    if (a != b) p[Math.max(a, b)] = Math.min(a, b);
  }

  /** x' = s R (x - c) + c + t, accumulated. */
  static final class Fit {
    double s = 1;
    double[] r = Math3.identity(), c, t = {0, 0, 0};
    int pairs, pairsBefore;
    double rms, rmsBefore, median, medianBefore, reach;

    /** Accepted: enough of the block lies on the main surface, more of it than before, and closer. */
    boolean improved() {
      return pairs >= MIN_PAIRS && pairs >= pairsBefore && (!(medianBefore >= 0) || pairs > pairsBefore || median < medianBefore);
    }

    double[] apply(double[] x) {
      double[] v = Math3.mv(r, Math3.sub(x, c));
      return Math3.add(Math3.add(Math3.times(v, s), c), t);
    }

    double[] shift() {
      return t;
    }

    double angle() {
      return Math.acos(Math.max(-1, Math.min(1, (r[0] + r[4] + r[8] - 1) / 2)));
    }
  }

  /** Reference points with a k-d tree and plane normals. */
  static final class Surface {
    final double[][] p;
    final double[][] normal;
    final KdTree tree;
    final double spacing;

    Surface(List<double[]> points) {
      p = points.toArray(new double[0][]);
      tree = new KdTree(p);
      normal = new double[p.length][];
      double[] nn = new double[p.length];
      java.util.stream.IntStream.range(0, p.length).parallel().forEach(i -> {
        int[] k = tree.nearest(p[i], NORMAL_NEIGHBOURS + 1);
        double[] m = new double[3];
        for (int j : k) m = Math3.add(m, p[j]);
        m = Math3.times(m, 1.0 / k.length);
        double[] cov = new double[9];
        for (int j : k) {
          double[] d = Math3.sub(p[j], m);
          for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) cov[3 * a + b] += d[a] * d[b];
        }
        double[][] eig = symmetricEigen(cov);
        // eig[0] = eigenvalues ascending, eig[1..3] = eigenvectors.
        double planarity = eig[0][0] / Math.max(1e-30, eig[0][1]);
        if (planarity < .3) normal[i] = eig[1];
        nn[i] = k.length > 1 ? Math3.norm(Math3.sub(p[k[1]], p[i])) : Double.NaN;
      });
      double[] f = Arrays.stream(nn).filter(Double::isFinite).sorted().toArray();
      spacing = f.length == 0 ? 1 : f[f.length / 2];
    }
  }

  static Fit fit(double[][] src, Surface ref) {
    Fit fit = new Fit();
    double[] c = new double[3];
    for (double[] x : src) c = Math3.add(c, x);
    fit.c = Math3.times(c, 1.0 / src.length);
    // Distances to the main surface within a generous radius (points far beyond it, such as an
    // oblique view's horizon, take no part and are not searched for long).
    double search = SEARCH_SPACINGS * ref.spacing;
    double[] d0 = new double[src.length];
    java.util.stream.IntStream.range(0, src.length).parallel().forEach(i -> {
      int j = ref.tree.nearestWithin(src[i], search);
      d0[i] = j < 0 ? Double.NaN : Math3.norm(Math3.sub(src[i], ref.p[j]));
    });
    double[] sorted = Arrays.stream(d0).filter(Double::isFinite).sorted().toArray();
    if (sorted.length < MIN_PAIRS) {
      fit.reach = 3 * ref.spacing;
      return fit;
    }
    // Start wide enough for the GPS disagreement of two flights, end at a few point spacings.
    double reach = Math.max(sorted[(int) (.6 * (sorted.length - 1))] * 2, 10 * ref.spacing);
    double floor = 3 * ref.spacing;
    double[] before = stats(src, fit, ref, floor);
    fit.pairsBefore = (int) before[0];
    fit.rmsBefore = before[1];
    fit.medianBefore = before[2];
    double[] residuals = null;
    while (true) {
      for (int it = 0; it < 15; it++) {
        double[] step = step(src, fit, ref, reach, residuals = new double[1]);
        if (step == null) break;
        double[] w = {step[0], step[1], step[2]};
        double angle = Math3.norm(w);
        double[] dr = angle < 1e-15 ? Math3.identity() : LidarReference.rodrigues(w[0], w[1], w[2]);
        double ds = Math.exp(step[6]);
        // x'' = ds dR (x' - c) + c + dt with x' = s R (x - c) + c + t.
        fit.r = Math3.mul(dr, fit.r);
        fit.t = Math3.add(Math3.times(Math3.mv(dr, fit.t), ds), new double[] {step[3], step[4], step[5]});
        fit.s *= ds;
        if (angle < 1e-7 && Math.abs(step[6]) < 1e-7 && Math.hypot(step[3], Math.hypot(step[4], step[5])) < 1e-4 * ref.spacing) break;
      }
      if (reach <= floor) break;
      reach = Math.max(floor, reach / 2);
    }
    fit.reach = reach;
    double[] after = stats(src, fit, ref, reach);
    fit.pairs = (int) after[0];
    fit.rms = after[1];
    fit.median = after[2];
    return fit;
  }

  /**
   * Point-to-plane statistics of the transformed source points that have a planar reference
   * neighbour within reach: {pairs, RMS, median absolute residual}.
   */
  static double[] stats(double[][] src, Fit fit, Surface ref, double reach) {
    double[] r = new double[src.length];
    java.util.stream.IntStream.range(0, src.length).parallel().forEach(i -> {
      double[] x = fit.apply(src[i]);
      int j = ref.tree.nearestWithin(x, reach);
      r[i] = j < 0 || ref.normal[j] == null ? Double.NaN : Math.abs(dot(ref.normal[j], Math3.sub(x, ref.p[j])));
    });
    double[] v = Arrays.stream(r).filter(Double::isFinite).sorted().toArray();
    double ss = 0;
    for (double x : v) ss += x * x;
    return v.length == 0 ? new double[] {0, Double.NaN, Double.NaN}
        : new double[] {v.length, Math.sqrt(ss / v.length), v[v.length / 2]};
  }

  /**
   * One damped Gauss-Newton step of the point-to-plane fit about the current centroid: unknowns
   * rotation vector (3), translation (3), log scale (1); Huber weights; pairs within reach.
   */
  static double[] step(double[][] src, Fit fit, Surface ref, double reach, double[] rmsOut) {
    double huber = Math.max(ref.spacing, reach / 3);
    // Normal equations per fixed chunk of points, in parallel; summed in chunk order (repeatable).
    int chunks = (src.length + CHUNK - 1) / CHUNK;
    double[][] parts = new double[chunks][];
    java.util.stream.IntStream.range(0, chunks).parallel().forEach(k -> {
      double[] s = new double[7 * 7 + 7 + 1];
      for (int i = k * CHUNK; i < Math.min(src.length, (k + 1) * CHUNK); i++) {
        double[] x = fit.apply(src[i]);
        int j = ref.tree.nearestWithin(x, reach);
        if (j < 0 || ref.normal[j] == null) continue;
        double[] nrm = ref.normal[j];
        double r = dot(nrm, Math3.sub(x, ref.p[j]));
        double[] v = Math3.sub(x, fit.c);
        double[] g = cross(v, nrm);
        double[] jac = {g[0], g[1], g[2], nrm[0], nrm[1], nrm[2], dot(nrm, v)};
        double w = Math.abs(r) <= huber ? 1 : huber / Math.abs(r);
        for (int p = 0; p < 7; p++) {
          s[49 + p] -= w * jac[p] * r;
          for (int q = 0; q < 7; q++) s[7 * p + q] += w * jac[p] * jac[q];
        }
        s[56]++;
      }
      parts[k] = s;
    });
    double[][] a = new double[7][7];
    double[] b = new double[7];
    int pairs = 0;
    for (double[] s : parts) {
      for (int p = 0; p < 7; p++) {
        b[p] += s[49 + p];
        for (int q = 0; q < 7; q++) a[p][q] += s[7 * p + q];
      }
      pairs += (int) s[56];
    }
    if (pairs < MIN_PAIRS) return null;
    // Damping towards the current (GPS) placement: unconstrained directions stay put.
    double trace = 0;
    for (int p = 0; p < 7; p++) trace += a[p][p];
    for (int p = 0; p < 7; p++) a[p][p] += 1e-6 * trace / 7 + 1e-9;
    double[] x = new double[7];
    boolean[] all = new boolean[7];
    Arrays.fill(all, true);
    double[] solved = LidarReference.solve(a, b, all);
    return solved;
  }

  /** Static 3-D k-d tree over a point array. */
  static final class KdTree {
    final double[][] p;
    final int[] index;

    KdTree(double[][] p) {
      this.p = p;
      index = new int[p.length];
      for (int i = 0; i < p.length; i++) index[i] = i;
      build(0, p.length, 0);
    }

    private void build(int lo, int hi, int axis) {
      if (hi - lo <= 1) return;
      int mid = (lo + hi) >>> 1;
      select(lo, hi - 1, mid, axis);
      build(lo, mid, (axis + 1) % 3);
      build(mid + 1, hi, (axis + 1) % 3);
    }

    private void select(int lo, int hi, int k, int axis) {
      while (hi > lo) {
        double pivot = p[index[(lo + hi) >>> 1]][axis];
        int i = lo, j = hi;
        while (i <= j) {
          while (p[index[i]][axis] < pivot) i++;
          while (p[index[j]][axis] > pivot) j--;
          if (i <= j) {
            int t = index[i];
            index[i] = index[j];
            index[j] = t;
            i++;
            j--;
          }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else return;
      }
    }

    /** The nearest point within {@code radius}, or -1. */
    int nearestWithin(double[] q, double radius) {
      int[] best = {-1};
      double[] dist = {radius * radius};
      search(0, p.length, 0, q, best, dist);
      return best[0];
    }

    /** Indices of the k nearest points, nearest first. */
    int[] nearest(double[] q, int k) {
      k = Math.min(k, p.length);
      int[] best = new int[k];
      double[] dist = new double[k];
      Arrays.fill(dist, Double.POSITIVE_INFINITY);
      Arrays.fill(best, -1);
      search(0, p.length, 0, q, best, dist);
      return best;
    }

    private void search(int lo, int hi, int axis, double[] q, int[] best, double[] dist) {
      if (hi <= lo) return;
      int mid = (lo + hi) >>> 1;
      int id = index[mid];
      double[] x = p[id];
      double dx = x[0] - q[0], dy = x[1] - q[1], dz = x[2] - q[2];
      double d = dx * dx + dy * dy + dz * dz;
      int k = best.length;
      if (d < dist[k - 1]) {
        int i = k - 1;
        while (i > 0 && dist[i - 1] > d) {
          dist[i] = dist[i - 1];
          best[i] = best[i - 1];
          i--;
        }
        dist[i] = d;
        best[i] = id;
      }
      double diff = q[axis] - x[axis];
      int next = (axis + 1) % 3;
      if (diff < 0) {
        search(lo, mid, next, q, best, dist);
        if (diff * diff < dist[k - 1]) search(mid + 1, hi, next, q, best, dist);
      } else {
        search(mid + 1, hi, next, q, best, dist);
        if (diff * diff < dist[k - 1]) search(lo, mid, next, q, best, dist);
      }
    }
  }
}
